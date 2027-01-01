#include <volasim/simulation/dynamic_object.h>
#include <volasim/simulation/mesh_renderable.h>
#include <volasim/simulation/physics_interface.h>
#include <volasim/simulation/shape_renderable.h>
#include <volasim/vehicles/drone.h>

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>

#include <algorithm>
#include <chrono>
#include <memory>

PhysicsInterface::PhysicsInterface() {
  JPH::RegisterDefaultAllocator();

  // Install trace and assert callbacks
  JPH::Trace = TraceImpl;

  JPH::Factory::sInstance = new JPH::Factory();

  // Register all physics types with the factory and install their collision handlers with the CollisionDispatch class.
  // If you have your own custom shape types you probably need to register their handlers with the CollisionDispatch before calling this function.
  // If you implement your own default material (PhysicsMaterial::sDefault) make sure to initialize it before this function or else this function will create one for you.
  JPH::RegisterTypes();

  // We need a temp allocator for temporary allocations during the physics update. We're
  // pre-allocating 10 MB to avoid having to do allocations during the physics update.
  // B.t.w. 10 MB is way too much for this example but it is a typical value you can use.
  // If you don't want to pre-allocate you can also use TempAllocatorMalloc to fall back to
  // malloc / free.
  temp_allocator_ = std::make_unique<JPH::TempAllocatorImpl>(10 * 1024 * 1024);

  // We need a job system that will execute physics jobs on multiple threads. Typically
  // you would implement the JobSystem interface yourself and let Jolt Physics run on top
  // of your own job scheduler. JobSystemThreadPool is an example implementation.
  job_system_ = std::make_unique<JPH::JobSystemThreadPool>(
      JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers,
      JPH::thread::hardware_concurrency() - 1);

  // This is the max amount of rigid bodies that you can add to the physics system. If you try to add more you'll get an error.
  // Note: This value is low because this is a simple test. For a real project use something in the order of 65536.
  const uint cMaxBodies = 1024;

  // This determines how many mutexes to allocate to protect rigid bodies from concurrent access. Set it to 0 for the default settings.
  const uint cNumBodyMutexes = 0;

  // This is the max amount of body pairs that can be queued at any time (the broad phase will detect overlapping
  // body pairs based on their bounding boxes and will insert them into a queue for the narrowphase). If you make this buffer
  // too small the queue will fill up and the broad phase jobs will start to do narrow phase work. This is slightly less efficient.
  // Note: This value is low because this is a simple test. For a real project use something in the order of 65536.
  const uint cMaxBodyPairs = 1024;

  // This is the maximum size of the contact constraint buffer. If more contacts (collisions between bodies) are detected than this
  // number then these contacts will be ignored and bodies will start interpenetrating / fall through the world.
  // Note: This value is low because this is a simple test. For a real project use something in the order of 10240.
  const uint cMaxContactConstraints = 1024;

  // Now we can create the actual physics system.
  physics_system_ = std::make_unique<JPH::PhysicsSystem>();
  physics_system_->SetGravity(JPH::Vec3(0., 0., -9.81));
  // PhysicsSystem physics_system;
  physics_system_->Init(cMaxBodies, cNumBodyMutexes, cMaxBodyPairs,
                        cMaxContactConstraints, broad_phase_layer_interface_,
                        object_vs_broadphase_layer_filter_,
                        object_vs_object_layer_filter_);

  // A body activation listener gets notified when bodies activate and go to sleep
  // Note that this is called from a job so whatever you do here needs to be thread safe.
  // Registering one is entirely optional.
  physics_system_->SetBodyActivationListener(&body_activation_listener_);

  // A contact listener gets notified when bodies (are about to) collide, and when they separate again.
  // Note that this is called from a job so whatever you do here needs to be thread safe.
  // Registering one is entirely optional.
  physics_system_->SetContactListener(&contact_listener_);

  // The main way to interact with the bodies in the physics system is through the body interface. There is a locking and a non-locking
  // variant of this. We're going to use the locking version (even though we're not planning to access bodies from multiple threads)
  JPH::BodyInterface& body_interface = physics_system_->GetBodyInterface();
}

PhysicsInterface::~PhysicsInterface() {
  // Entities own their DynamicObjects now; we only own the Jolt factory.
  delete JPH::Factory::sInstance;
  JPH::Factory::sInstance = nullptr;
}

void PhysicsInterface::update(double dt, WorldBuffer& world_buffer) {
  JPH::BodyInterface& body_interface = physics_system_->GetBodyInterface();

  // std::cout << "applying update at " << dt << " seconds\n";

  // 1. Apply each dynamic body's force/torque before stepping.
  for (const SimBody& sb : sim_bodies_) {
    DynamicObject& dynamics = sb.entity->getDynamics();
    dynamics.stepActuators(dt);

    Eigen::Vector3d force, rpy;
    dynamics.getForceAndTorque(force, rpy);

    JPH::Vec3 j_rpy(rpy[0], rpy[1], rpy[2]);
    JPH::Vec3 j_force(force[0], force[1], force[2]);
    // At the centre of mass: the torque already includes each motor's lever
    // arm about it.
    body_interface.AddTorque(sb.body, j_rpy);
    body_interface.AddForce(sb.body, j_force);
  }

  // 2. Step the physics system
  physics_system_->Update(dt, 1, temp_allocator_.get(), job_system_.get());

  // 3. Write the true physical state (post-collision) back to the dynamics and
  // into the pose buffer the renderer reads. Entities themselves are never
  // mutated here — their authored transform is the renderer's fallback.
  WorldSnapshot& poses = world_buffer.writeBuffer();

  for (const SimBody& sb : sim_bodies_) {
    JPH::RVec3 jolt_p;
    JPH::Quat  jolt_r;
    body_interface.GetPositionAndRotation(sb.body, jolt_p, jolt_r);

    JPH::RVec3 jolt_v;
    JPH::RVec3 jolt_w;
    body_interface.GetLinearAndAngularVelocity(sb.body, jolt_v, jolt_w);

    glm::vec3 pos(jolt_p[0], jolt_p[1], jolt_p[2]);
    glm::quat rot(jolt_r.GetW(), jolt_r.GetX(), jolt_r.GetY(), jolt_r.GetZ());

    DynamicObject& dynamics = sb.entity->getDynamics();
    dynamics.setTranslation(pos);
    dynamics.setRotation(rot);

    glm::vec3 vel(jolt_v[0], jolt_v[1], jolt_v[2]);
    glm::vec3 rpy(jolt_w[0], jolt_w[1], jolt_w[2]);

    dynamics.setVelocity(vel);
    dynamics.setAngularVelocity(rpy);

    // scale is authored, never simulated
    Transform pose = sb.entity->getLocalTransform();
    pose.position  = pos;
    pose.rotation  = rot;
    poses.set(sb.entity->getID(), pose);

    for (Entity* propeller : sb.propellers) {
      Transform spun = propeller->getLocalTransform();
      spun.rotation = glm::angleAxis(static_cast<float>(dynamics.propellerAngle(
                                         *propeller->propellerIndex())),
                                     glm::vec3(0.F, 0.F, 1.F));
      poses.set(propeller->getID(), spun);
    }
  }

  world_buffer.publish(std::chrono::steady_clock::now());
}

// TODO: Relax requirement that must be renderable b4 adding to display tree
void PhysicsInterface::handleEvent(Event* e) {
  using namespace JPH::literals;

  Entity* object = static_cast<DisplayEvent*>(e)->getAddedObject();

  if (e->getType() == "OBJ_ADD") {
    handleAdd(object);
  } else if (e->getType() == "OBJ_RM") {
    handleRemove(object);
  }
}

void PhysicsInterface::handleAdd(Entity* object) {
  const bool already_registered =
      static_bodies_.count(object) != 0 ||
      std::any_of(sim_bodies_.begin(), sim_bodies_.end(),
                  [object](const SimBody& sb) { return sb.entity == object; });

  if (already_registered || !object->isRenderable()) {
    return;
  }

  const bool       is_dynamic = object->isDynamic();
  JPH::EMotionType motion_type =
      is_dynamic ? JPH::EMotionType::Dynamic : JPH::EMotionType::Static;
  JPH::ObjectLayer layer = is_dynamic ? Layers::MOVING : Layers::NON_MOVING;

  JPH::BodyCreationSettings shape_settings;
  JPH::BodyInterface& body_interface = physics_system_->GetBodyInterface();

  const std::shared_ptr<Renderable> renderable = object->getRenderable();

  glm::vec3 pos = object->getTranslation();
  glm::quat ori = object->getRotation();

  switch (renderable->getType()) {

    case ShapeType::kSphere: {
      const std::shared_ptr<ShapeRenderable> shape_render =
          std::dynamic_pointer_cast<ShapeRenderable>(renderable);
      ShapeMetadata shape_meta = shape_render->getShapeMeta();

      shape_settings = JPH::BodyCreationSettings(
          new JPH::SphereShape(shape_meta.radius),
          JPH::RVec3(pos[0], pos[1], pos[2]),
          JPH::Quat(ori[0], ori[1], ori[2], ori[3]), motion_type, layer);
      break;
    }

    case ShapeType::kMesh: {
      const std::shared_ptr<MeshRenderable> mesh_render =
          std::dynamic_pointer_cast<MeshRenderable>(renderable);

      const std::vector<Eigen::MatrixX3d>& meshes = mesh_render->get_meshes();

      // No convex decomposition (e.g. purely visual meshes like sensors)
      // means no collision body at all.
      if (meshes.empty()) {
        return;
      }

      JPH::StaticCompoundShapeSettings compound_settings;

      for (const auto& verts : meshes) {

        std::vector<JPH::Vec3> jph_verts;
        jph_verts.reserve(verts.rows());
        for (int i = 0; i < verts.rows(); ++i) {
          jph_verts.emplace_back(verts(i, 0), verts(i, 1), verts(i, 2));
        }

        // Use Jolt's reference-counted pointer
        JPH::Ref<JPH::ConvexHullShapeSettings> hull_settings =
            new JPH::ConvexHullShapeSettings(jph_verts.data(),
                                             jph_verts.size());

        compound_settings.AddShape(JPH::Vec3::sZero(),  // local position offset
                                   JPH::Quat::sIdentity(),  // local rotation
                                   hull_settings  // Ref keeps it alive
        );
      }

      JPH::Shape::ShapeResult shape_result = compound_settings.Create();
      if (shape_result.HasError()) {
        throw std::runtime_error(shape_result.GetError().c_str());
      }

      JPH::RefConst<JPH::Shape> compound_shape = shape_result.Get();

      // A vehicle's centre of mass is its body origin: its inertia and motor
      // positions are given about that point. Jolt would take the collision
      // hulls' volume centroid instead (12 mm low on the hummingbird), which
      // makes thrust at the origin a torque about the centre Jolt rotates on.
      if (is_dynamic) {
        const JPH::OffsetCenterOfMassShapeSettings centred(
            -compound_shape->GetCenterOfMass(), compound_shape);
        JPH::Shape::ShapeResult centred_result = centred.Create();
        if (centred_result.HasError()) {
          throw std::runtime_error(centred_result.GetError().c_str());
        }
        compound_shape = centred_result.Get();
      }

      shape_settings = JPH::BodyCreationSettings(
          compound_shape, JPH::RVec3(pos[0], pos[1], pos[2]),
          JPH::Quat(ori[0], ori[1], ori[2], ori[3]), motion_type, layer);
      break;
    }

    case ShapeType::kCube: {
      const std::shared_ptr<ShapeRenderable> shape_render =
          std::dynamic_pointer_cast<ShapeRenderable>(renderable);
      ShapeMetadata shape_meta = shape_render->getShapeMeta();

      shape_settings = JPH::BodyCreationSettings(
          new JPH::BoxShape(JPH::Vec3(shape_meta.size / 2, shape_meta.size / 2,
                                      shape_meta.size / 2)),
          JPH::RVec3(pos[0], pos[1], pos[2]),
          JPH::Quat(ori[0], ori[1], ori[2], ori[3]), motion_type, layer);
      break;
    }

    case ShapeType::kCylinder: {
      const std::shared_ptr<ShapeRenderable> shape_render =
          std::dynamic_pointer_cast<ShapeRenderable>(renderable);
      ShapeMetadata shape_meta = shape_render->getShapeMeta();

      JPH::Quat align_rot = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 90.f);
      JPH::Quat renderable_ori(ori[1], ori[2], ori[3], ori[0]);
      shape_settings = JPH::BodyCreationSettings(
          new JPH::CylinderShape(shape_meta.height / 2., shape_meta.radius),
          JPH::RVec3(pos[0], pos[1], pos[2] + shape_meta.height / 2),
          align_rot * renderable_ori, motion_type, layer);
      break;
    }

    case ShapeType::kPlane: {
      const std::shared_ptr<ShapeRenderable> shape_render =
          std::dynamic_pointer_cast<ShapeRenderable>(renderable);
      ShapeMetadata shape_meta = shape_render->getShapeMeta();

      // in case max is somehow smaller than min
      double half_width  = fabs(shape_meta.x_max - shape_meta.x_min) / 2.;
      double half_height = fabs(shape_meta.y_max - shape_meta.y_min) / 2.;

      shape_settings = JPH::BodyCreationSettings(
          new JPH::BoxShape(JPH::Vec3(half_width, half_height, 0.5)),
          JPH::RVec3(pos[0], pos[1], pos[2] - 0.5),
          JPH::Quat(ori[1], ori[2], ori[3], ori[0]), motion_type, layer);
      break;
    }

    default: {
      std::cerr << "[physics interface] unhandled shape type; skipping body "
                   "creation\n";
      return;
    }
  }

  if (is_dynamic) {
    DynamicObject& dynamics = object->getDynamics();

    shape_settings.mOverrideMassProperties =
        JPH::EOverrideMassProperties::MassAndInertiaProvided;
    JPH::MassProperties mass_properties;
    mass_properties.mMass = dynamics.getMass();

    Eigen::Matrix3d inertia_mat = dynamics.getInertia();

    mass_properties.mInertia       = JPH::Mat44::sIdentity();
    mass_properties.mInertia(0, 0) = inertia_mat(0, 0);
    mass_properties.mInertia(1, 1) = inertia_mat(1, 1);
    mass_properties.mInertia(2, 2) = inertia_mat(2, 2);

    shape_settings.mMassPropertiesOverride = mass_properties;
  }

  JPH::BodyID body_id = body_interface.CreateAndAddBody(
      shape_settings, JPH::EActivation::Activate);

  if (is_dynamic) {
    std::vector<Entity*> propellers;
    for (const std::unique_ptr<Entity>& child : object->children()) {
      if (child->propellerIndex()) {
        propellers.push_back(child.get());
      }
    }
    sim_bodies_.push_back(
        {object, body_id, next_vehicle_id_++, std::move(propellers)});
  } else {
    static_bodies_.emplace(object, body_id);
  }
}

void PhysicsInterface::handleRemove(Entity* object) {
  JPH::BodyInterface& body_interface = physics_system_->GetBodyInterface();

  auto destroy = [&body_interface](JPH::BodyID body) {
    body_interface.RemoveBody(body);
    body_interface.DestroyBody(body);
  };

  auto static_it = static_bodies_.find(object);
  if (static_it != static_bodies_.end()) {
    destroy(static_it->second);
    static_bodies_.erase(static_it);
    return;
  }

  auto sim_it =
      std::find_if(sim_bodies_.begin(), sim_bodies_.end(),
                   [object](const SimBody& sb) { return sb.entity == object; });
  if (sim_it != sim_bodies_.end()) {
    destroy(sim_it->body);
    sim_bodies_.erase(sim_it);
  }
}
