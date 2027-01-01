// Evaluation-only Gazebo Classic 11 world plugin.
#include <gazebo/gazebo.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/ode/ODECollision.hh>
#include <gazebo/ode/ode.h>
#include <gazebo/physics/Contact.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/physics.hh>
#include <fcl/fcl.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <vector>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <string>
#include <unordered_map>

namespace gazebo
{
using Json = nlohmann::json;
using Vector = ignition::math::Vector3d;
using Geometry = fcl::CollisionGeometryd;
using CollisionPtr = physics::CollisionPtr;

class ContactEvaluator final : public WorldPlugin
{
  public: void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    world_ = world;
    output_.open(sdf->Get<std::string>("output"), std::ios::out | std::ios::app);
    if (!output_ || !world_->Physics())
    {
      gzerr << "Contact evaluator could not open its trace or access physics\n";
      return;
    }
    manager_ = world_->Physics()->GetContactManager();
    manager_->SetNeverDropContacts(true);
    begin_ = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &) { SamplePreStep(); });
    end_ = event::Events::ConnectWorldUpdateEnd([this]() { Record(); });
  }

  private: struct LinkMotion
  {
    Vector origin;
    Vector linear;
    Vector angular;

    Vector At(const Vector &position) const
    {
      return linear + angular.Cross(position - origin);
    }
  };

  private: static Json XYZ(const Vector &value)
  {
    return {value.X(), value.Y(), value.Z()};
  }

  private: static std::string ShapeName(const physics::Collision *collision)
  {
    return collision->GetLink()->GetName() + "::" + collision->GetName();
  }

  private: static bool SensorRay(const physics::Collision *collision)
  {
    const auto shape = collision->GetShape();
    return shape && (shape->HasType(physics::Base::RAY_SHAPE) ||
        shape->HasType(physics::Base::MULTIRAY_SHAPE));
  }

  private: static bool Support(const physics::Collision *collision)
  {
    const auto model = collision->GetModel()->GetName();
    return (model == "ground_plane" || model == "slip_ground_plane") &&
        ShapeName(collision) == "link::collision";
  }

  private: static bool WheelOrCaster(const physics::Collision *collision)
  {
    const auto part = collision->GetName();
    return part == "wheel_left_collision" || part == "wheel_right_collision" ||
        ShapeName(collision) == "caster_back_link::collision";
  }

  private: static Json Target(const physics::Collision *collision)
  {
    auto model = collision->GetModel()->GetName();
    auto shape = ShapeName(collision);
    auto label = model + "::" + shape;
    std::transform(label.begin(), label.end(), label.begin(),
        [](unsigned char c) { return std::tolower(c); });
    const bool explicitly_typed = label.find("dyn_obs") == 0 ||
        label.find("dynamic_obstacle") == 0 || label.find("debris") == 0 ||
        label.find("fallen_rock") == 0 || label.find("low_") == 0 ||
        label.find("lowobstacle") == 0 || label.find("person") == 0 ||
        label.find("human") == 0 || label.find("survivor") == 0 ||
        label.find("victim") == 0 || label.find("pet") == 0 ||
        label.find("dog") == 0 || label.find("cat") == 0;
    return !explicitly_typed && label.find("wall") != std::string::npos
        ? Json::array({model, shape}) : Json::array({model});
  }

  private: void SamplePreStep()
  {
    motions_.clear();
    for (const auto &model : world_->Models())
    {
      if (model->IsStatic())
        continue;
      for (const auto &link : model->GetLinks())
        motions_.emplace(link->GetId(), LinkMotion{
            link->WorldPose().Pos(), link->WorldLinearVel(), link->WorldAngularVel()});
    }
  }

  private: Vector Velocity(const physics::Collision *collision, const Vector &point) const
  {
    if (collision->GetModel()->IsStatic())
      return Vector::Zero;
    const auto state = motions_.find(collision->GetLink()->GetId());
    return state == motions_.end() ?
        Vector(std::numeric_limits<double>::quiet_NaN(), 0, 0) : state->second.At(point);
  }

  private: Json Pair(const physics::Contact &contact, const physics::Collision *robot,
      const physics::Collision *other, bool robot_is_first) const
  {
    auto part = robot->GetName();
    if (robot->GetLink()->GetName() == "caster_back_link")
      part = ShapeName(robot);
    Json points = Json::array();
    double force_sum = 0;
    bool force_valid = world_->Physics()->GetType() == "ode";
    for (int i = 0; i < contact.count; ++i)
    {
      const auto position = contact.positions[i];
      const auto normal = robot_is_first ? contact.normals[i] : -contact.normals[i];
      const auto local_force = robot_is_first ?
          contact.wrench[i].body1Force : contact.wrench[i].body2Force;
      const auto force = robot->GetLink()->WorldPose().Rot().RotateVector(local_force);
      const auto normal_force = std::abs(force.Dot(normal));
      force_valid = force_valid && std::isfinite(normal_force) && normal.Length() > 0.9;
      force_sum += normal_force;
      const double closing = -(Velocity(robot, position) - Velocity(other, position)).Dot(normal);
      points.push_back({{"p", XYZ(position)}, {"n", XYZ(normal)},
          {"depth_m", contact.depths[i]}, {"force_world", XYZ(force)},
          {"normal_approach_mps", std::isfinite(closing) ? Json(std::max(0.0, closing)) : Json()}});
    }
    return {{"robot", part}, {"robot_collision", robot->GetScopedName()},
        {"other", other->GetModel()->GetName()}, {"shape", ShapeName(other)},
        {"other_collision", other->GetScopedName()}, {"static", other->GetModel()->IsStatic()},
        {"force", force_valid ? Json(force_sum) : Json()}, {"points", points}};
  }

  private: static std::shared_ptr<Geometry> TriangleMesh(const CollisionPtr &collision)
  {
    // Use the facets actually installed in ODE. Mixed primitive index streams
    // and state overrides make reloading the source mesh ambiguous. ODE returns
    // scaled world points. Remove only the rigid transform used by Object().
    const auto ode = boost::dynamic_pointer_cast<physics::ODECollision>(collision);
    const auto id = ode ? ode->GetCollisionId() : nullptr;
    if (!id || dGeomGetClass(id) != dTriMeshClass)
      return {};
    const int count = dGeomTriMeshGetTriangleCount(id);
    if (count <= 0 || count > std::numeric_limits<int>::max() / 3)
      return {};
    const auto inverse = Transform(collision).inverse();
    std::vector<fcl::Vector3d> vertices;
    std::vector<fcl::Triangle> triangles;
    vertices.reserve(3 * count);
    triangles.reserve(count);
    for (int i = 0; i < count; ++i)
    {
      dVector3 a, b, c;
      dGeomTriMeshGetTriangle(id, i, &a, &b, &c);
      for (const auto point : {a, b, c})
      {
        vertices.emplace_back(inverse * fcl::Vector3d(point[0], point[1], point[2]));
        if (!vertices.back().allFinite())
          return {};
      }
      triangles.emplace_back(3 * i, 3 * i + 1, 3 * i + 2);
    }
    auto geometry = std::make_shared<fcl::BVHModel<fcl::OBBRSSd>>();
    if (geometry->beginModel() != fcl::BVH_OK ||
        geometry->addSubModel(vertices, triangles) != fcl::BVH_OK ||
        geometry->endModel() != fcl::BVH_OK)
      return {};
    return geometry;
  }

  private: std::shared_ptr<Geometry> Shape(const CollisionPtr &collision)
  {
    const auto found = shapes_.find(collision->GetId());
    if (found != shapes_.end())
      return found->second;
    const auto shape = collision->GetShape();
    std::shared_ptr<Geometry> geometry;
    if (const auto box = boost::dynamic_pointer_cast<physics::BoxShape>(shape))
    {
      const auto size = box->Size();
      geometry = std::make_shared<fcl::Boxd>(size.X(), size.Y(), size.Z());
    }
    else if (const auto cylinder = boost::dynamic_pointer_cast<physics::CylinderShape>(shape))
      geometry = std::make_shared<fcl::Cylinderd>(cylinder->GetRadius(), cylinder->GetLength());
    else if (const auto sphere = boost::dynamic_pointer_cast<physics::SphereShape>(shape))
      geometry = std::make_shared<fcl::Sphered>(sphere->GetRadius());
    else if (boost::dynamic_pointer_cast<physics::MeshShape>(shape))
      geometry = TriangleMesh(collision);
    shapes_.emplace(collision->GetId(), geometry);
    return geometry;
  }

  private: static fcl::Transform3d Transform(const CollisionPtr &collision)
  {
    const auto pose = collision->WorldPose();
    const auto q = pose.Rot();
    fcl::Transform3d result = fcl::Transform3d::Identity();
    result.linear() = Eigen::Quaterniond(q.W(), q.X(), q.Y(), q.Z()).toRotationMatrix();
    result.translation() = fcl::Vector3d(pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z());
    return result;
  }

  private: struct CachedObject
  {
    ignition::math::Pose3d pose;
    fcl::CollisionObjectd object;

    CachedObject(const std::shared_ptr<Geometry> &geometry, const CollisionPtr &collision)
      : pose(collision->WorldPose()), object(geometry, Transform(collision))
    {
    }
  };

  private: static bool SamePose(const ignition::math::Pose3d &a,
      const ignition::math::Pose3d &b)
  {
    return a.Pos().X() == b.Pos().X() && a.Pos().Y() == b.Pos().Y() &&
        a.Pos().Z() == b.Pos().Z() && a.Rot().W() == b.Rot().W() &&
        a.Rot().X() == b.Rot().X() && a.Rot().Y() == b.Rot().Y() &&
        a.Rot().Z() == b.Rot().Z();
  }

  private: const fcl::CollisionObjectd *Object(const CollisionPtr &collision)
  {
    const auto id = collision->GetId();
    auto found = objects_.find(id);
    if (found == objects_.end())
    {
      const auto geometry = Shape(collision);
      if (!geometry)
        return nullptr;
      found = objects_.try_emplace(id, geometry, collision).first;
    }
    else if (!SamePose(found->second.pose, collision->WorldPose()))
    {
      found->second.pose = collision->WorldPose();
      found->second.object.setTransform(Transform(collision));
      found->second.object.computeAABB();
    }
    return &found->second.object;
  }

  private: using MeshTree = fcl::BVHModel<fcl::OBBRSSd>;

  // FCL 0.7's sphere-triangle routine can leave its output unset on overlap
  // or a degenerate triangle. Traverse the same BVH and include closed edges
  // and vertices, even when a face collapses to a line or a point.
  private: static void PointDistanceSquared(const MeshTree &tree, int index,
      const fcl::Vector3d &p, double &best)
  {
    const auto &node = tree.getBV(index);
    const auto &box = node.bv.obb;
    const fcl::Vector3d gap = (box.axis.transpose() * (p - box.To)).cwiseAbs() - box.extent;
    if (gap.cwiseMax(0.0).squaredNorm() > best)
      return;
    if (!node.isLeaf())
    {
      PointDistanceSquared(tree, node.leftChild(), p, best);
      PointDistanceSquared(tree, node.rightChild(), p, best);
      return;
    }
    const auto &tri = tree.tri_indices[node.primitiveId()];
    const auto &a = tree.vertices[tri[0]];
    const auto &b = tree.vertices[tri[1]];
    const auto &c = tree.vertices[tri[2]];
    const fcl::Vector3d normal = (b - a).cross(c - a);
    const double area2 = normal.squaredNorm();
    bool inside = area2 > 0.0;
    for (int j = 0; j < 3; ++j)
    {
      const auto &start = tree.vertices[tri[j]];
      const fcl::Vector3d edge = tree.vertices[tri[(j + 1) % 3]] - start;
      const fcl::Vector3d delta = p - start;
      const double length2 = edge.squaredNorm();
      const double u = length2 > 0 ? std::clamp(delta.dot(edge) / length2, 0.0, 1.0) : 0.0;
      best = std::min(best, (delta - u * edge).squaredNorm());
      inside = inside && normal.dot(edge.cross(delta)) >= 0;
    }
    if (inside)
    {
      const double h = normal.dot(p - a);
      best = std::min(best, h * h / area2);
    }
  }

  private: static double Separation(const fcl::CollisionObjectd *a, const fcl::CollisionObjectd *b)
  {
    if (a->getObjectType() == fcl::OT_BVH)
      std::swap(a, b);
    if (b->getObjectType() == fcl::OT_BVH && a->getNodeType() == fcl::GEOM_SPHERE)
    {
      const auto &tree = static_cast<const MeshTree &>(*b->collisionGeometry());
      const auto &sphere = static_cast<const fcl::Sphered &>(*a->collisionGeometry());
      const fcl::Vector3d center = b->getTransform().inverse() * a->getTranslation();
      double best = std::numeric_limits<double>::infinity();
      PointDistanceSquared(tree, 0, center, best);
      return std::sqrt(best) - sphere.radius;
    }
    fcl::DistanceResultd result;
    return fcl::distance(a, b, fcl::DistanceRequestd(), result);
  }

  private: void Clearance(const physics::ModelPtr &robot, Json &row)
  {
    std::vector<const fcl::CollisionObjectd *> body;
    for (const auto &link : robot->GetLinks())
    {
      for (const auto &collision : link->GetCollisions())
      {
        if (SensorRay(collision.get()))
          continue;
        const auto *object = Object(collision);
        if (!object)
          return;
        body.push_back(object);
      }
    }
    if (body.empty())
      return;
    auto box = body.front()->getAABB();
    for (const auto *part : body)
      box += part->getAABB();
    struct Candidate
    {
      CollisionPtr collision;
      const fcl::CollisionObjectd *object;
      double bound;
    };
    std::vector<Candidate> candidates;
    double minimum = std::numeric_limits<double>::infinity();
    std::map<std::string, Json> near;
    for (const auto &model : world_->Models())
    {
      if (model == robot)
        continue;
      for (const auto &link : model->GetLinks())
      {
        for (const auto &collision : link->GetCollisions())
        {
          if (SensorRay(collision.get()) || Support(collision.get()))
            continue;
          const auto *obstacle = Object(collision);
          if (!obstacle)
            return;
          const double bound = box.distance(obstacle->getAABB());
          if (!std::isfinite(bound))
            return;
          candidates.push_back({collision, obstacle, bound});
        }
      }
    }
    // Visit the smallest lower bound first. The union AABB is only a
    // rejection test. Keep every possible near target, even after contact.
    if (candidates.empty())
      return;
    std::iter_swap(candidates.begin(), std::min_element(candidates.begin(), candidates.end(),
        [](const Candidate &a, const Candidate &b) { return a.bound < b.bound; }));
    for (const auto &candidate : candidates)
    {
      if (candidate.bound > std::max(minimum, 0.05))
        continue;
      for (const auto *part : body)
      {
        if (part->getAABB().distance(candidate.object->getAABB()) > std::max(minimum, 0.05))
          continue;
        const auto distance = Separation(part, candidate.object);
        if (!std::isfinite(distance) || distance == std::numeric_limits<double>::max())
          return;
        const auto clearance = std::max(0.0, distance);
        minimum = std::min(minimum, clearance);
        if (clearance < 0.05)
        {
          auto target = Target(candidate.collision.get());
          near.emplace(target.dump(), target);
        }
      }
    }
    if (std::isfinite(minimum))
      row["clearance"] = minimum;
    for (const auto &entry : near)
      row["near"].push_back(entry.second);
  }

  private: void Record()
  {
    const auto stamp = world_->SimTime();
    const auto tick = static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nsec;
    const auto step = world_->Iterations();
    if (tick <= last_tick_ || step <= last_step_)
      ++epoch_;
    last_tick_ = tick;
    last_step_ = step;
    const auto robot = world_->ModelByName("burger");
    const bool ready = robot && world_->PhysicsEnabled() && manager_->NeverDropContacts();
    Json row = {{"i", step}, {"t", tick}, {"epoch", epoch_},
        {"dt", std::llround(world_->Physics()->GetMaxStepSize() * 1e9)},
        {"pose", nullptr}, {"pairs", Json::array()}, {"near", Json::array()},
        {"clearance", nullptr}, {"ground_support_pairs", 0}};
    if (ready)
    {
      const auto pose = robot->WorldPose();
      row["pose"] = {pose.Pos().X(), pose.Pos().Y(), pose.Rot().Roll(), pose.Rot().Pitch()};
      row["pose_world"] = {pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z(),
          pose.Rot().Roll(), pose.Rot().Pitch(), pose.Rot().Yaw()};
      for (unsigned int i = 0; i < manager_->GetContactCount(); ++i)
      {
        const auto *contact = manager_->GetContact(i);
        if (!contact || !contact->collision1 || !contact->collision2 || contact->count < 1)
          continue;
        bool first = contact->collision1->GetModel() == robot;
        bool second = contact->collision2->GetModel() == robot;
        if (first == second)
          continue;
        const auto *own = first ? contact->collision1 : contact->collision2;
        const auto *other = first ? contact->collision2 : contact->collision1;
        if (SensorRay(own) || SensorRay(other))
          continue;
        if (Support(other) && WheelOrCaster(own))
        {
          row["ground_support_pairs"] = row["ground_support_pairs"].get<int>() + 1;
          continue;
        }
        row["pairs"].push_back(Pair(*contact, own, other, first));
      }
      Clearance(robot, row);
      if (!row["pairs"].empty() && !row["clearance"].is_null())
        row["clearance"] = 0.0;
    }
    output_ << row.dump() << '\n';
    if (world_->Iterations() % 25 == 0)
      output_.flush();
  }

  private: physics::WorldPtr world_;
  private: int64_t last_tick_ = -1;
  private: uint32_t last_step_ = 0;
  private: uint32_t epoch_ = 0;
  private: physics::ContactManager *manager_ = nullptr;
  private: std::ofstream output_;
  private: std::unordered_map<uint32_t, LinkMotion> motions_;
  private: std::unordered_map<uint32_t, std::shared_ptr<Geometry>> shapes_;
  private: std::unordered_map<uint32_t, CachedObject> objects_;
  private: event::ConnectionPtr begin_;
  private: event::ConnectionPtr end_;
};

GZ_REGISTER_WORLD_PLUGIN(ContactEvaluator)
}
