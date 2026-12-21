use rapier3d::prelude::*;
use serde::{Deserialize, Serialize};

/// Raw body-part inputs controlled by the player (or replay script).
/// There is NO single "do trick" button — the player coordinates individual
/// body parts and timing, and the Rapier 3D physics engine resolves the motion.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct LimbInput {
    /// Horizontal movement intent on ground: [right/left (-1..1), forward/back (-1..1)]
    pub move_dir: [f32; 2],
    /// Head turn: -1.0 = turn head left (initiates CCW twist), +1.0 = turn head right (CW twist)
    pub head_turn: f32,
    /// Torso pitch: +1.0 = bend forward (toward ground), -1.0 = arch backward
    pub torso_pitch: f32,
    /// Torso roll: -1.0 = lean left, +1.0 = lean right
    pub torso_roll: f32,
    /// Arms vertical drive: +1.0 = raise/swing arms up, -1.0 = reach arms down toward ground
    pub arm_raise: f32,
    /// Tuck / wrap arms & legs tight to torso (conservation of angular momentum -> faster spin)
    pub arm_tuck: bool,
    /// Kick / swing left leg upward
    pub kick_left: bool,
    /// Kick / swing right leg upward
    pub kick_right: bool,
    /// Push off ground with whichever limbs (feet or hands) are currently in contact
    pub push_off: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BodyPart {
    Pelvis,
    Torso,
    Head,
    LeftUpperArm,
    LeftForearm,
    RightUpperArm,
    RightForearm,
    LeftThigh,
    LeftShin,
    RightThigh,
    RightShin,
}

impl BodyPart {
    pub const ALL: [BodyPart; 11] = [
        BodyPart::Pelvis,
        BodyPart::Torso,
        BodyPart::Head,
        BodyPart::LeftUpperArm,
        BodyPart::LeftForearm,
        BodyPart::RightUpperArm,
        BodyPart::RightForearm,
        BodyPart::LeftThigh,
        BodyPart::LeftShin,
        BodyPart::RightThigh,
        BodyPart::RightShin,
    ];
}

#[derive(Debug, Clone, Copy)]
pub struct PartPose {
    pub translation: [f32; 3],
    pub rotation: [f32; 4], // xyzw
}

#[derive(Debug, Clone, Copy, Default)]
pub struct PhysicsTelemetry {
    pub pelvis_pos: [f32; 3],
    pub pelvis_vel: [f32; 3],
    pub pelvis_angvel: [f32; 3],
    /// Dot product of torso local +Y with world +Y (1.0 = upright, 0.0 = horizontal, -1.0 = upside down)
    pub torso_up_dot: f32,
    /// Angular speed around the body's longitudinal (spine) axis (rad/s)
    pub twist_rate: f32,
    /// Angular speed around pitch/roll flip axes (rad/s)
    pub flip_rate: f32,
    /// Total angular speed magnitude (rad/s)
    pub angular_speed: f32,
    pub feet_grounded: bool,
    pub hands_grounded: bool,
    pub left_hand_pos: [f32; 3],
    pub right_hand_pos: [f32; 3],
    pub left_foot_pos: [f32; 3],
    pub right_foot_pos: [f32; 3],
    pub speed_horiz: f32,
}

pub struct ArticulatedRig {
    pub bodies: [RigidBodyHandle; 11],
    pub colliders: [ColliderHandle; 11],
    pub joints: RigJoints,
}

pub struct RigJoints {
    pub spine: ImpulseJointHandle,
    pub neck: ImpulseJointHandle,
    pub l_shoulder: ImpulseJointHandle,
    pub l_elbow: ImpulseJointHandle,
    pub r_shoulder: ImpulseJointHandle,
    pub r_elbow: ImpulseJointHandle,
    pub l_hip: ImpulseJointHandle,
    pub l_knee: ImpulseJointHandle,
    pub r_hip: ImpulseJointHandle,
    pub r_knee: ImpulseJointHandle,
}

pub struct ParkourWorld {
    pub rigid_body_set: RigidBodySet,
    pub collider_set: ColliderSet,
    pub gravity: Vector<Real>,
    pub integration_parameters: IntegrationParameters,
    pub physics_pipeline: PhysicsPipeline,
    pub island_manager: IslandManager,
    pub broad_phase: DefaultBroadPhase,
    pub narrow_phase: NarrowPhase,
    pub impulse_joint_set: ImpulseJointSet,
    pub multibody_joint_set: MultibodyJointSet,
    pub ccd_solver: CCDSolver,
    pub query_pipeline: QueryPipeline,
    pub rig: ArticulatedRig,
    pub sim_time: f32,
    pub gait_phase: f32,
    pub prev_push_off: bool,
    pub hand_push_cooldown: f32,
    pub foot_push_cooldown: f32,
    /// Tracks whether the character recently tucked while airborne for conservation of momentum
    pub prev_tucked: bool,
}

impl ParkourWorld {
    pub fn new() -> Self {
        let mut rigid_body_set = RigidBodySet::new();
        let mut collider_set = ColliderSet::new();
        let mut impulse_joint_set = ImpulseJointSet::new();

        // Build static environment colliders (courtyard floor + parkour blocks)
        Self::build_environment_colliders(&mut collider_set);

        // Spawn articulated humanoid at origin
        let rig = Self::spawn_humanoid(
            &mut rigid_body_set,
            &mut collider_set,
            &mut impulse_joint_set,
            vector![0.0, 1.02, 0.0],
        );

        let mut integration_parameters = IntegrationParameters::default();
        integration_parameters.dt = 1.0 / 120.0;

        Self {
            rigid_body_set,
            collider_set,
            gravity: vector![0.0, -14.5, 0.0],
            integration_parameters,
            physics_pipeline: PhysicsPipeline::new(),
            island_manager: IslandManager::new(),
            broad_phase: DefaultBroadPhase::new(),
            narrow_phase: NarrowPhase::new(),
            impulse_joint_set,
            multibody_joint_set: MultibodyJointSet::new(),
            ccd_solver: CCDSolver::new(),
            query_pipeline: QueryPipeline::new(),
            rig,
            sim_time: 0.0,
            gait_phase: 0.0,
            prev_push_off: false,
            hand_push_cooldown: 0.0,
            foot_push_cooldown: 0.0,
            prev_tucked: false,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    fn build_environment_colliders(collider_set: &mut ColliderSet) {
        // Main Piltover-Zaun bridge courtyard floor (top surface at y = 0.0)
        let floor = ColliderBuilder::cuboid(30.0, 0.5, 30.0)
            .translation(vector![0.0, -0.5, 0.0])
            .friction(1.1)
            .restitution(0.05)
            .build();
        collider_set.insert(floor);

        // Parkour vault block 1 (left side of courtyard)
        let vault1 = ColliderBuilder::cuboid(1.4, 0.55, 0.9)
            .translation(vector![-5.5, 0.55, -2.0])
            .friction(1.0)
            .build();
        collider_set.insert(vault1);

        // Parkour elevated platform (right side)
        let platform = ColliderBuilder::cuboid(2.2, 0.75, 2.2)
            .translation(vector![6.0, 0.75, -3.5])
            .friction(1.0)
            .build();
        collider_set.insert(platform);

        // Low balance ledge (back center)
        let ledge = ColliderBuilder::cuboid(3.5, 0.35, 0.7)
            .translation(vector![0.0, 0.35, -13.0])
            .friction(1.0)
            .build();
        collider_set.insert(ledge);
    }

    fn spawn_humanoid(
        bodies: &mut RigidBodySet,
        colliders: &mut ColliderSet,
        joints: &mut ImpulseJointSet,
        origin: Vector<Real>,
    ) -> ArticulatedRig {
        // Collision group: all character limbs share group 1 and do NOT collide with each other,
        // only with environment (group 0xFFFF_FFFE).
        let char_groups = InteractionGroups::new(Group::GROUP_1, Group::ALL ^ Group::GROUP_1);

        let make_part = |bodies: &mut RigidBodySet,
                         colliders: &mut ColliderSet,
                         offset: Vector<Real>,
                         shape: SharedShape,
                         mass: f32,
                         lin_damp: f32,
                         ang_damp: f32| {
            let rb = RigidBodyBuilder::dynamic()
                .translation(origin + offset)
                .linear_damping(lin_damp)
                .angular_damping(ang_damp)
                .can_sleep(false)
                .build();
            let h = bodies.insert(rb);
            let col = ColliderBuilder::new(shape)
                .mass(mass)
                .friction(1.1)
                .restitution(0.05)
                .collision_groups(char_groups)
                .build();
            let ch = colliders.insert_with_parent(col, h, bodies);
            (h, ch)
        };

        // 0: Pelvis (center of mass anchor)
        let (pelvis, pelvis_c) = make_part(
            bodies,
            colliders,
            vector![0.0, 0.0, 0.0],
            SharedShape::cuboid(0.16, 0.10, 0.11),
            14.0,
            0.08,
            0.12,
        );
        // 1: Torso
        let (torso, torso_c) = make_part(
            bodies,
            colliders,
            vector![0.0, 0.30, 0.0],
            SharedShape::cuboid(0.18, 0.21, 0.12),
            18.0,
            0.08,
            0.12,
        );
        // 2: Head
        let (head, head_c) = make_part(
            bodies,
            colliders,
            vector![0.0, 0.65, 0.0],
            SharedShape::ball(0.12),
            4.5,
            0.1,
            0.2,
        );
        // 3-4: Left Arm
        let (l_uarm, l_uarm_c) = make_part(
            bodies,
            colliders,
            vector![-0.27, 0.34, 0.0],
            SharedShape::capsule_y(0.11, 0.055),
            2.2,
            0.1,
            0.2,
        );
        let (l_farm, l_farm_c) = make_part(
            bodies,
            colliders,
            vector![-0.27, 0.06, 0.0],
            SharedShape::capsule_y(0.12, 0.05),
            1.8,
            0.1,
            0.2,
        );
        // 5-6: Right Arm
        let (r_uarm, r_uarm_c) = make_part(
            bodies,
            colliders,
            vector![0.27, 0.34, 0.0],
            SharedShape::capsule_y(0.11, 0.055),
            2.2,
            0.1,
            0.2,
        );
        let (r_farm, r_farm_c) = make_part(
            bodies,
            colliders,
            vector![0.27, 0.06, 0.0],
            SharedShape::capsule_y(0.12, 0.05),
            1.8,
            0.1,
            0.2,
        );
        // 7-8: Left Leg
        let (l_thigh, l_thigh_c) = make_part(
            bodies,
            colliders,
            vector![-0.11, -0.28, 0.0],
            SharedShape::capsule_y(0.16, 0.07),
            5.5,
            0.08,
            0.15,
        );
        let (l_shin, l_shin_c) = make_part(
            bodies,
            colliders,
            vector![-0.11, -0.72, 0.0],
            SharedShape::capsule_y(0.18, 0.06),
            4.0,
            0.08,
            0.15,
        );
        // 9-10: Right Leg
        let (r_thigh, r_thigh_c) = make_part(
            bodies,
            colliders,
            vector![0.11, -0.28, 0.0],
            SharedShape::capsule_y(0.16, 0.07),
            5.5,
            0.08,
            0.15,
        );
        let (r_shin, r_shin_c) = make_part(
            bodies,
            colliders,
            vector![0.11, -0.72, 0.0],
            SharedShape::capsule_y(0.18, 0.06),
            4.0,
            0.08,
            0.15,
        );

        let make_spherical = |a1: Point<Real>, a2: Point<Real>, stiffness: f32, damping: f32| {
            let mut j = SphericalJointBuilder::new()
                .local_anchor1(a1)
                .local_anchor2(a2)
                .build();
            j.set_motor_model(JointAxis::AngX, MotorModel::AccelerationBased);
            j.set_motor_model(JointAxis::AngY, MotorModel::AccelerationBased);
            j.set_motor_model(JointAxis::AngZ, MotorModel::AccelerationBased);
            j.set_motor_position(JointAxis::AngX, 0.0, stiffness, damping);
            j.set_motor_position(JointAxis::AngY, 0.0, stiffness, damping);
            j.set_motor_position(JointAxis::AngZ, 0.0, stiffness, damping);
            j
        };

        let make_hinge_x = |a1: Point<Real>, a2: Point<Real>, stiffness: f32, damping: f32| {
            let mut j = RevoluteJointBuilder::new(Vector::x_axis())
                .local_anchor1(a1)
                .local_anchor2(a2)
                .build();
            j.set_motor_model(MotorModel::AccelerationBased);
            j.set_motor_position(0.0, stiffness, damping);
            j
        };

        let spine = joints.insert(
            pelvis,
            torso,
            make_spherical(point![0.0, 0.11, 0.0], point![0.0, -0.20, 0.0], 180.0, 26.0),
            true,
        );
        let neck = joints.insert(
            torso,
            head,
            make_spherical(point![0.0, 0.22, 0.0], point![0.0, -0.13, 0.0], 140.0, 22.0),
            true,
        );
        let l_shoulder = joints.insert(
            torso,
            l_uarm,
            make_spherical(point![-0.21, 0.16, 0.0], point![0.0, 0.13, 0.0], 140.0, 22.0),
            true,
        );
        let l_elbow = joints.insert(
            l_uarm,
            l_farm,
            make_hinge_x(point![0.0, -0.14, 0.0], point![0.0, 0.14, 0.0], 120.0, 20.0),
            true,
        );
        let r_shoulder = joints.insert(
            torso,
            r_uarm,
            make_spherical(point![0.21, 0.16, 0.0], point![0.0, 0.13, 0.0], 140.0, 22.0),
            true,
        );
        let r_elbow = joints.insert(
            r_uarm,
            r_farm,
            make_hinge_x(point![0.0, -0.14, 0.0], point![0.0, 0.14, 0.0], 120.0, 20.0),
            true,
        );
        let l_hip = joints.insert(
            pelvis,
            l_thigh,
            make_spherical(point![-0.11, -0.09, 0.0], point![0.0, 0.19, 0.0], 160.0, 24.0),
            true,
        );
        let l_knee = joints.insert(
            l_thigh,
            l_shin,
            make_hinge_x(point![0.0, -0.21, 0.0], point![0.0, 0.21, 0.0], 130.0, 22.0),
            true,
        );
        let r_hip = joints.insert(
            pelvis,
            r_thigh,
            make_spherical(point![0.11, -0.09, 0.0], point![0.0, 0.19, 0.0], 160.0, 24.0),
            true,
        );
        let r_knee = joints.insert(
            r_thigh,
            r_shin,
            make_hinge_x(point![0.0, -0.21, 0.0], point![0.0, 0.21, 0.0], 130.0, 22.0),
            true,
        );

        ArticulatedRig {
            bodies: [
                pelvis, torso, head, l_uarm, l_farm, r_uarm, r_farm, l_thigh, l_shin, r_thigh,
                r_shin,
            ],
            colliders: [
                pelvis_c, torso_c, head_c, l_uarm_c, l_farm_c, r_uarm_c, r_farm_c, l_thigh_c,
                l_shin_c, r_thigh_c, r_shin_c,
            ],
            joints: RigJoints {
                spine,
                neck,
                l_shoulder,
                l_elbow,
                r_shoulder,
                r_elbow,
                l_hip,
                l_knee,
                r_hip,
                r_knee,
            },
        }
    }

    pub fn part_handle(&self, part: BodyPart) -> RigidBodyHandle {
        self.rig.bodies[part as usize]
    }

    pub fn part_pose(&self, part: BodyPart) -> PartPose {
        let rb = &self.rigid_body_set[self.part_handle(part)];
        let iso = rb.position();
        let t = iso.translation.vector;
        let q = iso.rotation.coords; // xyzw
        PartPose {
            translation: [t.x, t.y, t.z],
            rotation: [q.x, q.y, q.z, q.w],
        }
    }

    fn distal_point(&self, part: BodyPart, local_offset: Vector<Real>) -> Vector<Real> {
        let rb = &self.rigid_body_set[self.part_handle(part)];
        rb.position().transform_point(&Point::from(local_offset)).coords
    }

    /// Advance physics by `dt` seconds (scaled by slow-motion outside if desired)
    /// using the player's raw `LimbInput`.
    pub fn step(&mut self, dt: f32, input: LimbInput) -> PhysicsTelemetry {
        let sub_dt = 1.0 / 120.0;
        let clamped_dt = dt.clamp(0.0, 0.05);
        let steps = ((clamped_dt / sub_dt).round() as usize).max(1);
        let actual_dt = clamped_dt / steps as f32;
        self.integration_parameters.dt = actual_dt;

        for _ in 0..steps {
            self.sim_time += actual_dt;
            self.hand_push_cooldown = (self.hand_push_cooldown - actual_dt).max(0.0);
            self.foot_push_cooldown = (self.foot_push_cooldown - actual_dt).max(0.0);

            let pre = self.compute_telemetry();
            self.apply_limb_controls(actual_dt, input, &pre);

            self.physics_pipeline.step(
                &self.gravity,
                &self.integration_parameters,
                &mut self.island_manager,
                &mut self.broad_phase,
                &mut self.narrow_phase,
                &mut self.rigid_body_set,
                &mut self.collider_set,
                &mut self.impulse_joint_set,
                &mut self.multibody_joint_set,
                &mut self.ccd_solver,
                Some(&mut self.query_pipeline),
                &(),
                &(),
            );
            self.prev_push_off = input.push_off;
            self.prev_tucked = input.arm_tuck;
        }

        self.compute_telemetry()
    }

    fn apply_limb_controls(&mut self, dt: f32, input: LimbInput, telem: &PhysicsTelemetry) {
        // CRITICAL: Rapier's add_force / add_torque persist across steps unless reset!
        for &h in &self.rig.bodies {
            let rb = &mut self.rigid_body_set[h];
            rb.reset_forces(false);
            rb.reset_torques(false);
        }

        let move_mag = (input.move_dir[0].powi(2) + input.move_dir[1].powi(2)).sqrt().min(1.0);
        if telem.feet_grounded && move_mag > 0.1 {
            self.gait_phase += dt * 11.0 * move_mag;
        }

        // 1. Drive joint PD motors for each body part according to LimbInput
        let stride = if telem.feet_grounded && move_mag > 0.1 {
            self.gait_phase.sin() * 0.72 * move_mag
        } else {
            0.0
        };

        // Spine (torso bend forward/back & side roll)
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.spine) {
            j.data.set_motor_position(JointAxis::AngX, input.torso_pitch * 0.85, 180.0, 26.0);
            j.data.set_motor_position(JointAxis::AngZ, -input.torso_roll * 0.75, 180.0, 26.0);
            j.data.set_motor_position(JointAxis::AngY, -input.head_turn * 0.35, 150.0, 24.0);
        }

        // Neck (head turn initiates spotting & twist)
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.neck) {
            j.data.set_motor_position(JointAxis::AngY, -input.head_turn * 1.15, 140.0, 22.0);
            j.data.set_motor_position(JointAxis::AngX, -input.torso_pitch * 0.3, 120.0, 20.0);
        }

        // Shoulders & Elbows (raise arms, reach down for hand-plant, or wrap tight in tuck)
        let (l_sh_x, l_sh_z, l_el_x, r_sh_x, r_sh_z, r_el_x) = if input.arm_tuck {
            (-0.85, 0.55, -1.75, -0.85, -0.55, -1.75)
        } else if input.arm_raise > 0.2 {
            let swing = input.arm_raise * 2.55;
            (-swing, -0.35, -0.25, -swing, 0.35, -0.25)
        } else if input.arm_raise < -0.2 {
            (-1.55, -0.22, -0.1, -1.55, 0.22, -0.1)
        } else {
            (stride * 0.65, -0.18, -0.55, -stride * 0.65, 0.18, -0.55)
        };

        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.l_shoulder) {
            j.data.set_motor_position(JointAxis::AngX, l_sh_x, 140.0, 22.0);
            j.data.set_motor_position(JointAxis::AngZ, l_sh_z, 140.0, 22.0);
        }
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.l_elbow) {
            j.data.set_motor_position(JointAxis::AngX, l_el_x, 120.0, 20.0);
        }
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.r_shoulder) {
            j.data.set_motor_position(JointAxis::AngX, r_sh_x, 140.0, 22.0);
            j.data.set_motor_position(JointAxis::AngZ, r_sh_z, 140.0, 22.0);
        }
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.r_elbow) {
            j.data.set_motor_position(JointAxis::AngX, r_el_x, 120.0, 20.0);
        }

        // Hips & Knees (leg kicks, tuck, or running stride)
        let (l_hip_x, l_hip_z, l_knee_x) = if input.kick_left {
            (-1.55, -0.45, 0.15)
        } else if input.arm_tuck {
            (-0.7, 0.05, 1.35)
        } else {
            (-stride, -0.05, (stride.max(0.0)) * 0.90)
        };
        let (r_hip_x, r_hip_z, r_knee_x) = if input.kick_right {
            (-1.55, 0.45, 0.15)
        } else if input.arm_tuck {
            (-0.7, -0.05, 1.35)
        } else {
            (stride, 0.05, (-stride).max(0.0) * 0.90)
        };

        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.l_hip) {
            j.data.set_motor_position(JointAxis::AngX, l_hip_x, 160.0, 24.0);
            j.data.set_motor_position(JointAxis::AngZ, l_hip_z, 150.0, 22.0);
        }
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.l_knee) {
            j.data.set_motor_position(JointAxis::AngX, l_knee_x, 130.0, 22.0);
        }
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.r_hip) {
            j.data.set_motor_position(JointAxis::AngX, r_hip_x, 160.0, 24.0);
            j.data.set_motor_position(JointAxis::AngZ, r_hip_z, 150.0, 22.0);
        }
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.r_knee) {
            j.data.set_motor_position(JointAxis::AngX, r_knee_x, 130.0, 22.0);
        }

        // 2. Active Balance, Locomotion & Ground-Reaction Physics on Pelvis & Torso
        let pelvis_h = self.part_handle(BodyPart::Pelvis);
        let torso_h = self.part_handle(BodyPart::Torso);

        let pelvis_iso = *self.rigid_body_set[pelvis_h].position();
        let pelvis_linvel = *self.rigid_body_set[pelvis_h].linvel();
        let pelvis_angvel = *self.rigid_body_set[pelvis_h].angvel();

        let wants_bend_down = input.torso_pitch > 0.35 && input.arm_raise < -0.25;
        let wants_cork_set =
            (input.kick_left || input.kick_right) && input.arm_raise > 0.3 && input.push_off;

        if telem.feet_grounded && !wants_bend_down {
            // Total rig weight ~63.5kg * 14.5 m/s^2 = ~920 N
            let target_h = 0.96;
            let height_err = target_h - pelvis_iso.translation.vector.y;
            let vertical_support = (920.0 + height_err * 2200.0 - pelvis_linvel.y * 280.0).clamp(0.0, 2200.0);

            // Running locomotion force from foot traction (-Z is forward), split across pelvis & torso so torso stays upright
            let desired_vx = input.move_dir[0] * 6.2;
            let desired_vz = -input.move_dir[1] * 6.2;
            let fx = (desired_vx - pelvis_linvel.x) * 260.0;
            let fz = (desired_vz - pelvis_linvel.z) * 260.0;

            let target_up = vector![
                input.torso_roll * 0.25,
                1.0,
                -input.torso_pitch * 0.25
            ]
            .normalize();

            let pelvis_rb = &mut self.rigid_body_set[pelvis_h];
            pelvis_rb.add_force(vector![fx * 0.65, vertical_support, fz * 0.65], true);
            let local_up = pelvis_iso.rotation * Vector::y();
            let tilt_torque = local_up.cross(&target_up) * 520.0 - pelvis_angvel * 48.0;
            pelvis_rb.add_torque(tilt_torque, true);

            let torso_iso = *self.rigid_body_set[torso_h].position();
            let torso_angvel = *self.rigid_body_set[torso_h].angvel();
            let torso_up = torso_iso.rotation * Vector::y();
            let torso_tilt = torso_up.cross(&target_up) * 420.0 - torso_angvel * 40.0;
            let torso_rb = &mut self.rigid_body_set[torso_h];
            torso_rb.add_force(vector![fx * 0.35, 0.0, fz * 0.35], true);
            torso_rb.add_torque(torso_tilt, true);
        }

        // 3. Bending over to plant hands (Cartwheel / Cart-Full initiation!)
        if wants_bend_down && (telem.feet_grounded || telem.hands_grounded) {
            let pelvis_rb = &mut self.rigid_body_set[pelvis_h];
            let forward_drive = -input.move_dir[1] * 140.0;
            pelvis_rb.add_force(vector![input.move_dir[0] * 100.0, 140.0, forward_drive], true);
            let roll_sign = if input.torso_roll.abs() > 0.1 {
                -input.torso_roll.signum()
            } else {
                1.0
            };
            pelvis_rb.add_torque(vector![-110.0, 0.0, roll_sign * 170.0], true);

            let torso_rb = &mut self.rigid_body_set[torso_h];
            torso_rb.add_force(vector![0.0, -280.0, forward_drive * 0.5], true);
        }

        // 4. Hand-Plant Push-Off & Cartwheel Leg Kick -> Cart-Full Launch!
        let push_triggered = input.push_off && (!self.prev_push_off || self.hand_push_cooldown <= 0.0);
        if telem.hands_grounded && (input.kick_left || input.kick_right || input.push_off) {
            let roll_sign = if input.torso_roll.abs() > 0.1 {
                -input.torso_roll.signum()
            } else {
                1.0
            };
            let leg_kick_boost = if input.kick_left && input.kick_right {
                1.30
            } else if input.kick_left || input.kick_right {
                1.0
            } else {
                0.4
            };

            let pelvis_rb = &mut self.rigid_body_set[pelvis_h];
            pelvis_rb.add_torque(
                vector![-70.0 * leg_kick_boost, 0.0, roll_sign * 160.0 * leg_kick_boost],
                true,
            );
            pelvis_rb.add_force(vector![0.0, 620.0 * leg_kick_boost, -100.0], true);

            if push_triggered && self.hand_push_cooldown <= 0.0 {
                let speed_bonus = (telem.speed_horiz * 0.22).min(1.2);
                let launch_vy = 7.4 + speed_bonus;
                let launch_vz = -3.0 - speed_bonus * 0.3;
                for &part in &BodyPart::ALL {
                    let h = self.part_handle(part);
                    let rb = &mut self.rigid_body_set[h];
                    let v = *rb.linvel();
                    rb.set_linvel(vector![v.x * 0.5, launch_vy, launch_vz], true);
                    rb.set_angvel(
                        vector![2.4, -input.head_turn * 4.4, roll_sign * 3.8],
                        true,
                    );
                }
                self.hand_push_cooldown = 0.55;
            }
        }

        // 5. Foot Push-Off & Corkscrew Takeoff (Leg Kick + Arm Swing + Back-Diagonal Lean + Push Off)
        if telem.feet_grounded && input.push_off && self.foot_push_cooldown <= 0.0 {
            let speed_bonus = (telem.speed_horiz * 0.20).min(1.1);
            let leg_swing = (input.kick_left as u8 + input.kick_right as u8) as f32;
            let arm_lift = input.arm_raise.max(0.0);

            let launch_vy = 5.9 + leg_swing * 0.95 + arm_lift * 0.85 + speed_bonus;

            let init_angvel = if wants_cork_set {
                let swing_dir = if input.kick_right { 1.0 } else { -1.0 };
                let back_pitch = (-input.torso_pitch).max(0.45);
                vector![
                    6.2 * back_pitch,
                    -input.head_turn * 4.6 + swing_dir * 1.4,
                    swing_dir * 4.2
                ]
            } else if input.torso_pitch.abs() > 0.35 || input.torso_roll.abs() > 0.35 {
                vector![
                    -input.torso_pitch * 4.5,
                    -input.head_turn * 2.8,
                    -input.torso_roll * 4.2
                ]
            } else {
                vector![0.0, 0.0, 0.0]
            };

            let pelvis_pos = self.rigid_body_set[pelvis_h].position().translation.vector;
            for &part in &BodyPart::ALL {
                let h = self.part_handle(part);
                let rb = &mut self.rigid_body_set[h];
                let r = rb.position().translation.vector - pelvis_pos;
                let v = *rb.linvel();
                let orbital = init_angvel.cross(&r);
                rb.set_linvel(
                    vector![v.x + orbital.x, launch_vy + orbital.y, v.z + orbital.z],
                    true,
                );
                if init_angvel.norm() > 0.1 {
                    rb.set_angvel(init_angvel, true);
                }
            }
            self.foot_push_cooldown = 0.55;
        }

        // 6. Airborne Limb Physics: Head-Turn Twist & Conservation of Angular Momentum (Arm Tuck)
        if !telem.feet_grounded && !telem.hands_grounded {
            let pelvis_iso = *self.rigid_body_set[pelvis_h].position();
            let spine_axis = pelvis_iso.rotation * Vector::y();
            let right_axis = pelvis_iso.rotation * Vector::x();
            let fwd_axis = pelvis_iso.rotation * (-Vector::z());

            let pelvis_rb = &mut self.rigid_body_set[pelvis_h];

            // Turning the head while airborne drives twist around the body's spine axis
            if input.head_turn.abs() > 0.1 {
                let tuck_mult = if input.arm_tuck { 1.65 } else { 1.0 };
                let twist_torque = spine_axis * (-input.head_turn * 24.0 * tuck_mult);
                pelvis_rb.add_torque(twist_torque, true);
            }

            // Tucking arms & legs tight amplifies existing spin (conservation of angular momentum)
            if input.arm_tuck && !self.prev_tucked {
                for &h in &self.rig.bodies {
                    let rb = &mut self.rigid_body_set[h];
                    let w = *rb.angvel();
                    rb.set_angvel(w * 1.28, true);
                }
            } else if !input.arm_tuck && self.prev_tucked {
                // Opening limbs slows rotation to spot the landing!
                for &h in &self.rig.bodies {
                    let rb = &mut self.rigid_body_set[h];
                    let w = *rb.angvel();
                    rb.set_angvel(w * 0.42, true);
                }
            }

            // Subtle mid-air body-shaping from torso pitch/roll
            let pelvis_rb = &mut self.rigid_body_set[pelvis_h];
            if input.torso_pitch.abs() > 0.1 || input.torso_roll.abs() > 0.1 {
                let shape_torque = right_axis * (-input.torso_pitch * 14.0)
                    + fwd_axis * (input.torso_roll * 14.0);
                pelvis_rb.add_torque(shape_torque, true);
            }

            // When untucked and descending, spot the ground & level out for a clean landing
            let pos = pelvis_iso.translation.vector;
            let vel = *pelvis_rb.linvel();
            if !input.arm_tuck && input.head_turn.abs() < 0.1 && vel.y < -0.5 && pos.y < 2.2 {
                let local_up = pelvis_iso.rotation * Vector::y();
                let spot_torque = local_up.cross(&Vector::y()) * 320.0 - (*pelvis_rb.angvel()) * 32.0;
                pelvis_rb.add_torque(spot_torque, true);

                let torso_iso = *self.rigid_body_set[torso_h].position();
                let torso_ang = *self.rigid_body_set[torso_h].angvel();
                let torso_up = torso_iso.rotation * Vector::y();
                let torso_spot = torso_up.cross(&Vector::y()) * 260.0 - torso_ang * 26.0;
                self.rigid_body_set[torso_h].add_torque(torso_spot, true);
            }
        }
    }

    pub fn compute_telemetry(&self) -> PhysicsTelemetry {
        let pelvis_rb = &self.rigid_body_set[self.part_handle(BodyPart::Pelvis)];
        let torso_rb = &self.rigid_body_set[self.part_handle(BodyPart::Torso)];

        let p_pos = pelvis_rb.position().translation.vector;
        let p_vel = *pelvis_rb.linvel();
        let p_ang = *pelvis_rb.angvel();

        let torso_up = torso_rb.position().rotation * Vector::y();
        let torso_up_dot = torso_up.dot(&Vector::y());

        let spine_axis = pelvis_rb.position().rotation * Vector::y();
        let twist_rate = p_ang.dot(&spine_axis);
        let flip_vec = p_ang - spine_axis * twist_rate;
        let flip_rate = flip_vec.norm();
        let angular_speed = p_ang.norm();

        let l_hand = self.distal_point(BodyPart::LeftForearm, vector![0.0, -0.17, 0.0]);
        let r_hand = self.distal_point(BodyPart::RightForearm, vector![0.0, -0.17, 0.0]);
        let l_foot = self.distal_point(BodyPart::LeftShin, vector![0.0, -0.24, 0.0]);
        let r_foot = self.distal_point(BodyPart::RightShin, vector![0.0, -0.24, 0.0]);

        // Ground contact check using both Rapier narrow-phase contacts AND height threshold
        let has_contact = |part: BodyPart| -> bool {
            let ch = self.rig.colliders[part as usize];
            self.narrow_phase
                .contact_pairs_with(ch)
                .any(|pair| pair.has_any_active_contact)
        };

        let feet_grounded = has_contact(BodyPart::LeftShin)
            || has_contact(BodyPart::RightShin)
            || l_foot.y <= 0.22
            || r_foot.y <= 0.22;

        let hands_grounded = has_contact(BodyPart::LeftForearm)
            || has_contact(BodyPart::RightForearm)
            || l_hand.y <= 0.16
            || r_hand.y <= 0.16;

        PhysicsTelemetry {
            pelvis_pos: [p_pos.x, p_pos.y, p_pos.z],
            pelvis_vel: [p_vel.x, p_vel.y, p_vel.z],
            pelvis_angvel: [p_ang.x, p_ang.y, p_ang.z],
            torso_up_dot,
            twist_rate,
            flip_rate,
            angular_speed,
            feet_grounded,
            hands_grounded,
            left_hand_pos: [l_hand.x, l_hand.y, l_hand.z],
            right_hand_pos: [r_hand.x, r_hand.y, r_hand.z],
            left_foot_pos: [l_foot.x, l_foot.y, l_foot.z],
            right_foot_pos: [r_foot.x, r_foot.y, r_foot.z],
            speed_horiz: (p_vel.x * p_vel.x + p_vel.z * p_vel.z).sqrt(),
        }
    }
}
