#include "lazydash/dash/BodyConflicts.h"

#include "lazydash/robot/Formation.h"

#include <algorithm>

namespace lazydash::dash {

namespace {

/// The meshes stick out of their spheres by up to 22 mm (measured on 100,000 contacts).
constexpr double kScreenPadding = 0.04;

/// Object vertices in the second place of a key, apart from every arm's geometry.
std::int64_t objectIdentity(int vertex) { return -1 - static_cast<std::int64_t>(vertex); }

} // namespace

BodyConflicts::BodyConflicts(const MotionHypergraph &hm, const BodyModels &models, const MeshVerifier &mesh,
                             bool margin)
    : hm_(hm), models_(models), mesh_(mesh), margin_(margin),
      spheres_(comotion::CollisionChecker::Backend::Spheres) {}

const BodyConflicts::Body &BodyConflicts::body(const ArmState &s) {
    auto &entry = bodies_[s];
    if (entry.screen)
        return entry;
    const auto spheres = [&](int r, int g) -> Model { return g < 0 ? Model(models_.arm(r)) : models_.holding(r, g); };
    const auto meshes = [&](int r, int g) -> Model {
        return g < 0 ? Model(models_.armMesh(r)) : models_.holdingMesh(r, g);
    };
    auto screen = std::make_shared<comotion::RobotModel>(*spheres(s.robot, s.holding));
    screen->setCollisionPadding(kScreenPadding);
    entry.screen = screen;
    // The contacts that the state allows: with the block it grasps, or in a handoff.
    const auto allow = [&](const Model &plain, const auto &modelOf) -> Model {
        if (s.contact_object < 0 && s.contact_robot < 0)
            return plain;
        auto touching = std::make_shared<comotion::RobotModel>(*plain);
        const auto grasp = models_.graspSet(s.robot).grasp(static_cast<std::size_t>(s.contact_grasp));
        if (s.contact_object >= 0)
            allowGraspContact(*touching, grasp, *models_.object(s.contact_object));
        else
            allowExchangeContact(*touching, grasp, *modelOf(s.contact_robot, s.other_grasp),
                                 models_.graspSet(s.contact_robot).grasp(static_cast<std::size_t>(s.other_grasp)));
        return touching;
    };
    entry.mesh = allow(meshes(s.robot, s.holding), meshes);
    if (margin_)
        entry.spheres = allow(spheres(s.robot, s.holding), spheres);
    return entry;
}

bool BodyConflicts::collide(const Body &a, const std::vector<double> &qa, const Body &b,
                            const std::vector<double> &qb) const {
    if (spheres_.isValidPair(*a.screen, qa, *b.screen, qb))
        return false;
    return (margin_ && !spheres_.isValidPair(*a.spheres, qa, *b.spheres, qb)) ||
           !mesh_.checker().isValidPair(*a.mesh, qa, *b.mesh, qb);
}

bool BodyConflicts::collide(const Arm &a, Step step_a, const Arm &b, Step step_b) {
    return collide(body(a.roadmap->state()), config(a, step_a), body(b.roadmap->state()), config(b, step_b));
}

bool BodyConflicts::collide(const Arm &a, Step step, int object_vertex) {
    const Eigen::Vector3d p = hm_.position(object_vertex);
    const Model &object = models_.object(hm_.graph().vertex(object_vertex).object);
    return collide(body(a.roadmap->state()), config(a, step), {object, object, object}, {p.x(), p.y(), p.z()});
}

Step BodyConflicts::meeting(const Arm &a, const Arm &b, Step offset) {
    const Key key{identity(a) << 32 | identity(b), offset};
    if (const auto it = meeting_.find(key); it != meeting_.end())
        return it->second;
    const Step last = std::min(a.roadmap->edge(a.edge).steps, offset + b.roadmap->edge(b.edge).steps);
    Step found = -1;
    for (Step k = std::max(0, offset); k < last && found < 0; ++k)
        if (collide(a, k, b, k - offset))
            found = k;
    meeting_.emplace(key, found);
    return found;
}

Step BodyConflicts::delayPast(const Arm &a, const Arm &b, Step offset, Step at) {
    const Key key{identity(a) << 32 | identity(b), offset};
    if (const auto it = delay_.find(key); it != delay_.end())
        return it->second;
    const Step steps_a = a.roadmap->edge(a.edge).steps, steps_b = b.roadmap->edge(b.edge).steps;
    // With each step of delay the collision moves only a little, so look for it from where
    // it was last (`near`, on b's edge) outwards.
    Step near = at - offset, delay = 1;
    for (;; ++delay) {
        const Step shift = delay - offset; // b is this far along when a starts
        const Step first = std::max(0, shift), last = std::min(steps_b, shift + steps_a) - 1;
        bool found = false;
        near = std::clamp(near, first, std::max(first, last));
        for (Step d = 0; !found && (near - d >= first || near + d <= last); ++d)
            for (const Step k : {near - d, near + d})
                if (!found && k >= first && k <= last && collide(a, k - shift, b, k)) {
                    found = true;
                    near = k;
                }
        if (!found)
            break;
    }
    delay_.emplace(key, delay);
    return delay;
}

template <class Collides>
const std::vector<Interval> &BodyConflicts::steps(const Arm &a, Key key, Collides &&collides) {
    if (const auto it = touching_.find(key); it != touching_.end())
        return it->second;
    const Step last = a.roadmap->edge(a.edge).steps;
    std::vector<Interval> hits, backwards;
    for (Step k = 0; k <= last; ++k)
        if (collides(k)) {
            if (hits.empty() || hits.back().to < k)
                hits.push_back({k, k});
            hits.back().to = k + 1;
        }
    for (auto it = hits.rbegin(); it != hits.rend(); ++it)
        backwards.push_back({last - it->to + 1, last - it->from + 1});
    touching_.emplace(Key{key[0] ^ 1, key[1]}, std::move(backwards));
    return touching_.emplace(key, std::move(hits)).first->second;
}

const std::vector<Interval> &BodyConflicts::touching(const Arm &a, const Arm &b) {
    return steps(a, {identity(a), identity(b)}, [&](Step k) { return collide(a, k, b, 0); });
}

const std::vector<Interval> &BodyConflicts::touching(const Arm &a, int object_vertex) {
    return steps(a, {identity(a), objectIdentity(object_vertex)},
                 [&](Step k) { return collide(a, k, object_vertex); });
}

bool BodyConflicts::clash(const Arm &a, const Arm &b) {
    const Key key{std::min(identity(a), identity(b)), std::max(identity(a), identity(b))};
    if (const auto it = clash_.find(key); it != clash_.end())
        return it->second;
    return clash_.emplace(key, collide(a, 0, b, 0)).first->second;
}

bool BodyConflicts::clash(const Arm &a, int object_vertex) {
    const Key key{identity(a), objectIdentity(object_vertex)};
    if (const auto it = clash_.find(key); it != clash_.end())
        return it->second;
    return clash_.emplace(key, collide(a, 0, object_vertex)).first->second;
}

} // namespace lazydash::dash
