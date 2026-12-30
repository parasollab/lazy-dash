#include "lazydash/smart/MotionChecks.h"

#include "lazydash/smart/Stopwatch.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace lazydash::smart {

namespace {

constexpr std::size_t kStride = 16;       // timesteps between the configurations of a track
constexpr std::size_t kObstacleSteps = 4; // timesteps between checks against obstacles
constexpr std::size_t kForever = std::numeric_limits<std::size_t>::max() / 2;
constexpr std::size_t kMaxMemory = 200'000'000; // numbers (0.8 GB) in tracks before they are forgotten
constexpr std::size_t kMaxSpheres = 64; // per link
constexpr double kMeshMargin = 0.025; // the meshes of the UR5e and the gantry reach at most 23 mm out of the spheres

std::size_t idx(int i) { return static_cast<std::size_t>(i); }

std::uint64_t key(int a, int b) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(a)) << 32) | static_cast<std::uint32_t>(b);
}

MotionChecks::Config between(const MotionChecks::Config &a, const MotionChecks::Config &b, double s) {
    MotionChecks::Config q(a.size());
    for (std::size_t j = 0; j < q.size(); ++j)
        q[j] = a[j] + s * (b[j] - a[j]);
    return q;
}

} // namespace

struct MotionChecks::Body {
    struct Link {
        int index = -1;             // in the robot model
        std::size_t begin = 0, end = 0; // its spheres
        bool grips = false;         // may touch an object that the arm picks or places
        bool hand = false;          // may touch the other hand and object at a handoff
    };
    std::vector<Link> links;
    std::vector<Eigen::Vector3d> centers; // in the frame of the link
    std::vector<float> radii;
    float padding = 0.0f, box_margin = 0.0f;
    std::vector<std::pair<std::size_t, std::size_t>> self; // links that may collide with each other
    std::shared_ptr<const comotion::RobotModel> spheres, mesh; // no mesh: the spheres contain it
    std::unique_ptr<comotion::RobotModel> touching;            // the mesh, with the contacts of a transition allowed

    void add(const comotion::LinkInfo &link) {
        Link l{link.index, centers.size(), 0, false, false};
        for (const auto &s : link.collision_spheres) {
            centers.push_back(s.center);
            radii.push_back(static_cast<float>(s.radius));
        }
        l.end = centers.size();
        if (l.end - l.begin > kMaxSpheres)
            throw std::invalid_argument("MotionChecks: too many spheres on " + link.name);
        if (l.end > l.begin)
            links.push_back(l);
    }
};

/// The spheres at one configuration: all x, then all y, then all z.
using Pose = std::vector<float>;

struct MotionChecks::Interval {
    std::size_t begin = 0, end = 0; // timesteps
    const Body *body = nullptr;
    std::shared_ptr<const Pose> from, to;
    float bend = 0.0f;      // how far the spheres are from straight lines in between
    std::vector<Box> links; // around what each link sweeps, padded
    Box all;
    int spot = -1, handoff = -1;
    bool still = true, leaves = false;
    bool holds = false;  // the arm has an object
    Config q_from, q_to; // for the meshes
};

struct MotionChecks::Track {
    std::vector<Interval> intervals; // the last one is the end configuration, forever
    Box all;
    std::size_t memory = 0;
};

struct MotionChecks::Obstacle {
    Box box;
    Eigen::Vector3f center, axis;
    float radius, half_height; // a sphere: half_height < 0

    /// Whether a sphere touches it.
    bool meets(const Eigen::Vector3f &c, float r) const {
        const Eigen::Vector3f v = c - center;
        if (half_height < 0.0f)
            return v.squaredNorm() < (r + radius) * (r + radius);
        const float along = v.dot(axis);
        const float outside = std::max(0.0f, std::abs(along) - half_height);
        const float beside = std::max(0.0f, (v - along * axis).norm() - radius);
        return outside * outside + beside * beside < r * r;
    }
};

MotionChecks::~MotionChecks() = default;

MotionChecks::MotionChecks(const BodyModels &models, const MeshVerifier &mesh) : models_(models), mesh_(mesh) {
    for (int r = 0; r < models.numRobots(); ++r) {
        const auto &grasps = models.graspSet(r);
        same_.emplace_back();
        for (std::size_t g = 0; g < grasps.size(); ++g) {
            const Eigen::Vector3d at = grasps.grasp(g).ee_T_object.translation();
            std::size_t first = 0;
            while ((grasps.grasp(first).ee_T_object.translation() - at).norm() > 1e-6)
                ++first;
            same_.back().push_back(static_cast<int>(first));
        }
    }
    for (const auto &s : models.scene().spheres) {
        const Eigen::Array3f c = s.center.cast<float>().array();
        const auto r = static_cast<float>(s.radius);
        obstacles_.push_back({{c - r, c + r}, c.matrix(), Eigen::Vector3f::UnitZ(), r, -1.0f});
    }
    for (const auto &c : models.scene().cylinders) {
        const Eigen::Array3d axis = c.axis.normalized().array();
        const Eigen::Array3d half = c.half_height * axis.abs() + c.radius * (1.0 - axis.square()).max(0.0).sqrt();
        const Eigen::Array3d center = c.center.array();
        obstacles_.push_back({{(center - half).cast<float>(), (center + half).cast<float>()},
                              c.center.cast<float>(), c.axis.normalized().cast<float>(), static_cast<float>(c.radius),
                              static_cast<float>(c.half_height)});
    }
    object_ = std::make_unique<Body>();
    object_->spheres = object_->mesh = models.object(0); // all objects share one collision radius
    for (const auto &link : object_->spheres->links())
        object_->add(link);
    object_->padding = static_cast<float>(models.object(0)->collisionPadding());
}

const MotionChecks::Body &MotionChecks::body(int arm, int grasp) {
    auto &entry = bodies_[{arm, grasp}];
    if (entry)
        return *entry;
    entry = std::make_unique<Body>();
    Body &b = *entry;
    b.spheres = models_.arm(arm);
    if (grasp >= 0)
        b.spheres = models_.holding(arm, grasp);
    b.padding = b.box_margin = static_cast<float>(b.spheres->collisionPadding());
    const Grasp hand = models_.graspSet(arm).grasp(0);
    const auto named = [&](const std::vector<std::string> &names, const std::string &name) {
        return name == hand.ee_link || std::find(names.begin(), names.end(), name) != names.end();
    };
    for (const auto &link : b.spheres->links()) {
        const std::size_t before = b.links.size();
        b.add(link);
        if (b.links.size() > before) {
            b.links.back().grips = named(hand.contact_links, link.name);
            b.links.back().hand = named(hand.hand_links, link.name) || link.name == kHeldObjectLink;
        }
    }
    for (std::size_t i = 0; i < b.links.size(); ++i)
        for (std::size_t j = i + 1; j < b.links.size(); ++j)
            if (!b.spheres->isSelfCollisionDisabled(b.links[i].index, b.links[j].index))
                b.self.emplace_back(i, j);
    if (models_.scene().arms[idx(arm)].type == "iiwa14_suction")
        return b;
    b.mesh = models_.armMesh(arm);
    if (grasp >= 0)
        b.mesh = models_.holdingMesh(arm, grasp);
    b.box_margin = std::max(b.box_margin, static_cast<float>(kMeshMargin));
    b.touching = std::make_unique<comotion::RobotModel>(*b.mesh);
    allowGraspContact(*b.touching, hand, *models_.object(0));
    const auto canHandOver = [&](int r) { // gantries have no wrist, and cannot
        const auto &model = *models_.armMesh(r);
        return std::all_of(hand.hand_links.begin(), hand.hand_links.end(),
                           [&](const std::string &link) { return model.linkIndex(link) >= 0; });
    };
    for (int r = 0; r < models_.numRobots() && canHandOver(arm); ++r)
        if (r != arm && canHandOver(r))
            allowExchangeContact(*b.touching, hand, *models_.armMesh(r), models_.graspSet(r).grasp(0));
    return b;
}

int MotionChecks::addMotion(int arm, std::vector<Phase> phases) {
    Motion motion{arm, std::move(phases), 0};
    for (auto &phase : motion.phases) {
        motion.steps += phase.steps;
        phase.grasp = sameAs(arm, phase.grasp);
    }
    motions_.push_back(std::move(motion));
    tracks_.emplace_back();
    return static_cast<int>(motions_.size()) - 1;
}

int MotionChecks::addSpot(const Eigen::Vector3d &position) {
    Interval rest;
    rest.end = kForever;
    rest.body = object_.get();
    rest.q_from = rest.q_to = {position.x(), position.y(), position.z()};
    const std::size_t n = object_->centers.size();
    Pose pose(3 * n);
    for (std::size_t i = 0; i < n; ++i)
        for (std::size_t k = 0; k < 3; ++k)
            pose[k * n + i] = static_cast<float>(object_->centers[i][static_cast<Eigen::Index>(k)] +
                                                 position[static_cast<Eigen::Index>(k)]);
    rest.from = rest.to = std::make_shared<Pose>(std::move(pose));
    for (const auto &link : object_->links) {
        Box box;
        for (std::size_t i = link.begin; i < link.end; ++i) {
            const Eigen::Array3f c((*rest.from)[i], (*rest.from)[n + i], (*rest.from)[2 * n + i]);
            box.grow({c - object_->radii[i], c + object_->radii[i]});
        }
        rest.links.push_back(box);
        rest.all.grow(box);
    }
    auto track = std::make_unique<Track>();
    track->all = rest.all;
    track->intervals.push_back(std::move(rest));
    resting_.push_back(std::move(track));
    spots_.push_back(position);
    return static_cast<int>(spots_.size()) - 1;
}

MotionChecks::Config MotionChecks::configAt(const Motion &motion, std::size_t t) {
    for (const auto &phase : motion.phases) {
        if (t < phase.steps)
            return between(phase.from, phase.to, static_cast<double>(t) / static_cast<double>(phase.steps));
        t -= phase.steps;
    }
    return motion.phases.back().to;
}

const MotionChecks::Track &MotionChecks::track(int id) {
    if (tracks_[idx(id)])
        return *tracks_[idx(id)];
    const Motion &motion = motions_[idx(id)];
    auto out = std::make_unique<Track>();
    std::size_t begin = 0;
    for (std::size_t p = 0; p < motion.phases.size(); ++p) {
        const Phase &phase = motion.phases[p];
        const Body &b = body(motion.arm, phase.grasp);
        const std::size_t n = b.centers.size();
        const auto at = [&](const Config &q) {
            const auto T = b.spheres->getLinkTransforms(q);
            auto pose = std::make_shared<Pose>(3 * n);
            for (const auto &link : b.links) {
                const Eigen::Affine3d &frame = T[idx(link.index)];
                for (std::size_t i = link.begin; i < link.end; ++i) {
                    const Eigen::Vector3f c = (frame * b.centers[i]).cast<float>();
                    (*pose)[i] = c.x();
                    (*pose)[n + i] = c.y();
                    (*pose)[2 * n + i] = c.z();
                }
            }
            return std::shared_ptr<const Pose>(std::move(pose));
        };
        const auto addInterval = [&](std::size_t t0, std::size_t t1, const auto &from, const auto &to, const Config &q0,
                                     const Config &q1) {
            Interval x{t0, t1, &b, from, to, 0.0f, {}, {}, phase.spot, phase.handoff, phase.from == phase.to,
                       phase.leaves, phase.grasp >= 0, {}, {}};
            if (from != to) {
                const auto middle = at(between(q0, q1, 0.5));
                for (std::size_t i = 0; i < n; ++i) {
                    float square = 0.0f;
                    for (std::size_t k = 0; k < 3; ++k) {
                        const std::size_t j = k * n + i;
                        const float d = (*middle)[j] - 0.5f * ((*from)[j] + (*to)[j]);
                        square += d * d;
                    }
                    x.bend = std::max(x.bend, square);
                }
                x.bend = std::sqrt(x.bend);
            }
            if (b.mesh) {
                x.q_from = q0;
                x.q_to = q1;
            }
            for (const auto &link : b.links) {
                Box box;
                for (std::size_t i = link.begin; i < link.end; ++i)
                    for (const auto &pose : {from, to}) {
                        const Eigen::Array3f c((*pose)[i], (*pose)[n + i], (*pose)[2 * n + i]);
                        const float r = b.radii[i] + b.box_margin + x.bend;
                        box.grow({c - r, c + r});
                    }
                x.links.push_back(box);
                x.all.grow(box);
            }
            out->memory += 3 * n + 6 * b.links.size();
            out->all.grow(x.all);
            out->intervals.push_back(std::move(x));
        };
        Config q = phase.from;
        auto pose = at(q);
        for (std::size_t t = 0; t < phase.steps;) {
            const std::size_t next = std::min(t + kStride, phase.steps);
            const Config q1 = between(phase.from, phase.to, static_cast<double>(next) / static_cast<double>(phase.steps));
            const auto pose1 = at(q1);
            addInterval(begin + t, begin + next, pose, pose1, q, q1);
            t = next;
            q = q1;
            pose = pose1;
        }
        begin += phase.steps;
        if (p + 1 == motion.phases.size())
            addInterval(begin, kForever, pose, pose, q, q);
    }
    if ((memory_ += out->memory) > kMaxMemory) {
        for (auto &t : tracks_)
            t.reset();
        memory_ = out->memory;
    }
    return *(tracks_[idx(id)] = std::move(out));
}

bool MotionChecks::apart(const Interval &a, std::size_t link_a, const Interval &b, std::size_t link_b,
                         std::size_t begin, std::size_t end, float padding) {
    // Where the spheres of a link are at both ends.
    struct Ends {
        std::size_t n = 0;
        std::array<std::array<float, kMaxSpheres>, 6> c;
        const float *radius = nullptr;
    };
    const auto place = [&](const Interval &x, std::size_t link, Ends &out) {
        const auto &l = x.body->links[link];
        const std::size_t n = x.body->centers.size();
        const auto length = static_cast<float>(x.end - x.begin);
        const float s0 = static_cast<float>(begin - x.begin) / length, s1 = static_cast<float>(end - x.begin) / length;
        out.n = l.end - l.begin;
        out.radius = x.body->radii.data() + l.begin;
        for (std::size_t k = 0; k < 3; ++k) {
            const float *from = x.from->data() + k * n + l.begin, *to = x.to->data() + k * n + l.begin;
            for (std::size_t i = 0; i < out.n; ++i) {
                out.c[k][i] = from[i] + s0 * (to[i] - from[i]);
                out.c[k + 3][i] = from[i] + s1 * (to[i] - from[i]);
            }
        }
    };
    padding += a.bend + b.bend;
    Ends x, y;
    place(a, link_a, x);
    place(b, link_b, y);
    for (std::size_t i = 0; i < x.n; ++i) {
        const float ax = x.c[0][i], ay = x.c[1][i], az = x.c[2][i], bx = x.c[3][i], by = x.c[4][i], bz = x.c[5][i];
        const float radius = x.radius[i] + padding;
        int hits = 0;
        for (std::size_t j = 0; j < y.n; ++j) { // the least distance of two points in linear motion
            const float dx = ax - y.c[0][j], dy = ay - y.c[1][j], dz = az - y.c[2][j];
            const float ex = bx - y.c[3][j] - dx, ey = by - y.c[4][j] - dy, ez = bz - y.c[5][j] - dz;
            const float square = ex * ex + ey * ey + ez * ez + 1e-12f;
            const float s = std::min(1.0f, std::max(0.0f, -(dx * ex + dy * ey + dz * ez) / square));
            const float x1 = dx + s * ex, y1 = dy + s * ey, z1 = dz + s * ez;
            const float reach = radius + y.radius[j];
            hits += x1 * x1 + y1 * y1 + z1 * z1 < reach * reach;
        }
        if (hits > 0)
            return false;
    }
    return true;
}

/// Whether the hands may touch: one of them has the object, and both arms come to the same
/// handoff, or leave it, or one is there.
bool MotionChecks::handOver(const Interval &a, const Interval &b) {
    return a.handoff >= 0 && a.handoff == b.handoff && a.holds != b.holds &&
           (a.still || b.still || a.leaves == b.leaves);
}

/// Calls visit(interval of a, interval of b, begin, end) for the intervals that overlap in
/// time and space, until it returns false.
template <class Visit> bool MotionChecks::together(const Track &a, const Track &b, const Visit &visit) {
    for (std::size_t i = 0, j = 0; i < a.intervals.size() && j < b.intervals.size();) {
        const Interval &x = a.intervals[i], &y = b.intervals[j];
        const std::size_t begin = std::max(x.begin, y.begin), end = std::min(x.end, y.end);
        if (begin <= end && x.all.meets(y.all) && !visit(x, y, begin, end))
            return false;
        i += x.end <= y.end;
        j += y.end <= x.end;
    }
    return true;
}

/// The meshes at every timestep from `begin` to `end`.
bool MotionChecks::meshesClear(const Interval &a, const Interval &b, std::size_t begin, std::size_t end,
                               bool contact) const {
    const auto at = [](const Interval &x, std::size_t t) {
        return x.end == kForever
                   ? x.q_from
                   : between(x.q_from, x.q_to, static_cast<double>(t - x.begin) / static_cast<double>(x.end - x.begin));
    };
    const auto model = [&](const Interval &x) -> const comotion::RobotModel & {
        return contact && x.body->touching ? *x.body->touching : *x.body->mesh;
    };
    for (std::size_t t = begin; t <= (end == kForever ? begin : end); ++t)
        if (!mesh_.checker().isValidPair(model(a), at(a, t), model(b), at(b, t)))
            return false;
    return true;
}

bool MotionChecks::clear(int a, int b) {
    if (a > b)
        std::swap(a, b);
    const auto [it, fresh] = pairs_.try_emplace(key(a, b), true);
    if (!fresh)
        return it->second;
    const Stopwatch watch(seconds_);
    if (motions_[idx(a)].arm == motions_[idx(b)].arm)
        throw std::logic_error("MotionChecks: two motions of one arm");
    track(a);
    const Track &y = track(b), &x = track(a); // `b` may have made it forget `a`
    if (!x.all.meets(y.all))
        return true;
    ++checked_;
    bool near = false; // links that only their meshes can keep apart
    it->second = together(x, y, [&](const Interval &p, const Interval &q, std::size_t begin, std::size_t end) {
        const bool contact = handOver(p, q);
        const float padding = p.body->padding + q.body->padding;
        for (std::size_t i = 0; i < p.links.size(); ++i) {
            if (!p.links[i].meets(q.all))
                continue;
            for (std::size_t j = 0; j < q.links.size(); ++j) {
                if (!p.links[i].meets(q.links[j]))
                    continue;
                near = true;
                if (!(contact && p.body->links[i].hand && q.body->links[j].hand) &&
                    !apart(p, i, q, j, begin, end, padding))
                    return false;
            }
        }
        return true;
    });
    if (it->second && near && (x.intervals.front().body->mesh || y.intervals.front().body->mesh))
        it->second = together(x, y, [&](const Interval &p, const Interval &q, std::size_t begin, std::size_t end) {
            return meshesClear(p, q, begin, end, handOver(p, q));
        });
    return it->second;
}

bool MotionChecks::clearOfSpot(int id, int spot) {
    const auto [it, fresh] = against_spots_.try_emplace(key(id, spot), true);
    if (!fresh)
        return it->second;
    const Stopwatch watch(seconds_);
    const Track &x = track(id), &y = *resting_[idx(spot)];
    if (!x.all.meets(y.all))
        return true;
    ++checked_;
    it->second = together(x, y, [&](const Interval &p, const Interval &q, std::size_t begin, std::size_t end) {
        const bool contact = p.spot == spot;
        if (contact && p.holds)
            return true; // it is the object from there
        for (std::size_t i = 0; i < p.links.size(); ++i)
            for (std::size_t j = 0; j < q.links.size(); ++j)
                if (p.links[i].meets(q.links[j]) && !(contact && p.body->links[i].grips) &&
                    !apart(p, i, q, j, begin, end, p.body->padding + q.body->padding))
                    return false;
        return !p.body->mesh || meshesClear(p, q, begin, end, contact);
    });
    return it->second;
}

bool MotionChecks::clearOfScene(int id) {
    const Stopwatch watch(seconds_);
    const Track &x = track(id);
    std::vector<const Obstacle *> near;
    for (const auto &o : obstacles_)
        if (o.box.meets(x.all))
            near.push_back(&o);
    for (const Interval &p : x.intervals) {
        for (const auto &[i, j] : p.body->self)
            if (p.links[i].meets(p.links[j]) && !apart(p, i, p, j, p.begin, p.end, 0.0f))
                return false;
        const std::size_t n = p.body->centers.size();
        const std::size_t checks = p.end == kForever ? 1 : (p.end - p.begin + kObstacleSteps - 1) / kObstacleSteps;
        for (std::size_t l = 0; l < p.links.size(); ++l)
            for (const auto *o : near) {
                if (!o->box.meets(p.links[l]))
                    continue;
                for (std::size_t i = p.body->links[l].begin; i < p.body->links[l].end; ++i) {
                    const Eigen::Vector3f from((*p.from)[i], (*p.from)[n + i], (*p.from)[2 * n + i]);
                    const Eigen::Vector3f to((*p.to)[i], (*p.to)[n + i], (*p.to)[2 * n + i]);
                    // Between two of the checks, a sphere gets no deeper into an obstacle than `between`.
                    const float radius = p.body->radii[i] + p.body->padding + p.bend;
                    const Eigen::Vector3f way = (to - from) / static_cast<float>(checks);
                    const float between = way.squaredNorm() / (8.0f * radius);
                    for (std::size_t c = 0; c < checks; ++c)
                        if (o->meets(from + static_cast<float>(c) * way, radius + between))
                            return false;
                }
            }
    }
    for (const Phase &phase : motions_[idx(id)].phases)
        if (const Body &b = body(motions_[idx(id)].arm, phase.grasp);
            b.mesh && !mesh_.pathValid(*b.mesh, {phase.from, phase.to}))
            return false;
    return true;
}

} // namespace lazydash::smart
