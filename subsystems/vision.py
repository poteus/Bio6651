from wpilib import Field2d, SmartDashboard, DriverStation
from wpimath.geometry import Pose2d, Rotation2d, Translation2d
from phoenix6.hardware import Pigeon2
from phoenix6 import utils
import ntcore
import commands2
import wpilib


class Vision(commands2.Subsystem):
    """Subscribes to Limelight MegaTag1/MegaTag2 pose streams, seeds Pigeon 2 yaw,
    publishes pose telemetry, and feeds vision measurements into the drivetrain."""

    def __init__(self, limelight_names, drivetrain):
        super().__init__()

        # Tracks whether initial Pigeon 2 / pose heading seeding has completed
        self.mt2_seeded = False
        # Sliding window of stable MegaTag1 yaw samples used before seeding
        self.pigeon_array = []

        # Delay timer so initial vision/gyro readings settle before seeding
        self.seed_timer = wpilib.Timer()
        self.seed_timer.start()

        self.drivetrain = drivetrain

        # NetworkTables client and list of configured Limelight host/table names
        self.instance = ntcore.NetworkTableInstance.getDefault()
        self.limelight_names = limelight_names

        # NetworkTables subscribers for MegaTag1 (botpose_wpiblue) and MegaTag2 (botpose_orb_wpiblue)
        self.mt1_subscribers = {}
        self.mt2_subscribers = {}

        # Publishers to send IMU mode and robot gyro orientation/rate back to each Limelight
        self.drivetrain_publishers = {}
        self.imu_publishers = {}
        self.orientation_publishers = {}

        # Publishers for rounded arrays to keep Elastic/SmartDashboard displays readable
        self.elastic_publishers = {}

        # Field2d widget and flag for dashboard visualization
        self.field = Field2d()
        SmartDashboard.putData("Field", self.field)
        SmartDashboard.putBoolean("mt2_seeded", False)

        # Set up topics for every Limelight in limelight_names
        for name in self.limelight_names:
            table = self.instance.getTable(name)
            self.mt1_subscribers[name] = table.getDoubleArrayTopic("botpose_wpiblue").subscribe([])
            self.mt2_subscribers[name] = table.getDoubleArrayTopic("botpose_orb_wpiblue").subscribe([])

            # Start in mode 1 (EXTERNAL_SEED) so Limelight's internal IMU tracks external yaw
            self.imu_publishers[name] = table.getIntegerTopic("imumode_set").publish()
            self.set_imu_mode(name, 1)

            # [yaw_deg, yaw_rate_deg_per_sec, pitch, pitch_rate, roll, roll_rate]
            self.orientation_publishers[name] = table.getDoubleArrayTopic("robot_orientation_set").publish()

            self.elastic_publishers[f"{name}/botpose_wpiblue_rounded"] = table.getDoubleArrayTopic("botpose_wpiblue_rounded").publish()
            self.elastic_publishers[f"{name}/botpose_orb_wpiblue_rounded"] = table.getDoubleArrayTopic("botpose_orb_wpiblue_rounded").publish()

        # Publish current drivetrain Pose2d struct under Drivetrain/Pose2d
        posetable = self.instance.getTable("Drivetrain")
        self.drivetrain_publisher = posetable.getStructTopic("Pose2d", Pose2d).publish()

    def re_init(self):
        self.mt2_seeded = False
        self.seed_timer.reset()

        SmartDashboard.putBoolean("mt2_seeded", False)

    def set_imu_mode(self, limelight_name, mode=1):
        """Sets the Limelight 4 internal IMU fusion mode for `limelight_name`.

        0: EXTERNAL_ONLY (Uses external gyro only)
        1: EXTERNAL_SEED (Seeds internal IMU to match external yaw)
        2: INTERNAL_ONLY (Uses internal IMU only)
        3: INTERNAL_MT1_ASSIST (Internal IMU + MT1 vision yaw)
        4: INTERNAL_EXTERNAL_ASSIST (Internal IMU + external gyro)
        """
        self.imu_publishers[limelight_name].set(mode)

    def periodic(self):
        # Read current fused drivetrain pose and Pigeon 2 gyro yaw / yaw rate
        pose = self.drivetrain.get_state().pose
        yaw_deg = pose.rotation().degrees()
        yaw_rate_deg_per_sec = self.drivetrain.pigeon2.get_angular_velocity_z_world().value
        pigeon_yaw = self.drivetrain.pigeon2.get_yaw().value

        # Update Field2d, Pose2d struct topic, and numeric SmartDashboard readouts
        self.field.setRobotPose(pose)
        self.drivetrain_publisher.set(pose)
        SmartDashboard.putNumber("Pose X", round(pose.X(), 1))
        SmartDashboard.putNumber("Pose Y", round(pose.Y(), 1))
        SmartDashboard.putNumber("Pose Yaw", round(yaw_deg, 1))
        SmartDashboard.putNumber("PigeonYaw", round(pigeon_yaw, 2))

        for name in self.limelight_names:
            # Feed current Pigeon 2 yaw and yaw rate to Limelight for MegaTag2 solve
            self.orientation_publishers[name].set(
                [pigeon_yaw, yaw_rate_deg_per_sec, 0.0, 0.0, 0.0, 0.0]
            )

            # Pull latest MT1 and MT2 arrays and publish rounded copies for Elastic
            mt1_new_array = []
            mt1 = self.mt1_subscribers[name].get()

            mt2_new_array = []
            mt2 = self.mt2_subscribers[name].get()

            for i in range(len(mt1)):
                mt1_new_array.append(round(mt1[i], 1))

            for i in range(len(mt2)):
                mt2_new_array.append(round(mt2[i], 1))

            self.elastic_publishers[f"{name}/botpose_wpiblue_rounded"].set(mt1_new_array)
            self.elastic_publishers[f"{name}/botpose_orb_wpiblue_rounded"].set(mt2_new_array)

            # Fuse valid MegaTag2 X/Y updates into the drivetrain estimator
            self._process_mt2(name, yaw_rate_deg_per_sec)

            # Once past the 2s delay and not yet seeded, collect 10 consistent MT1 yaws (index 5)
            if self.mt2_seeded == False and len(mt1) >= 11 and mt1[0] != 0 and self.seed_timer.hasElapsed(2.0):
                self.pigeon_array.append(mt1[5])

                if len(self.pigeon_array) == 10:
                    print("pigeon array more than 10", len(self.pigeon_array))
                    max_difference = 0
                    mean = sum(self.pigeon_array) / len(self.pigeon_array)

                    # Check spread across the 10 samples to ensure the robot/reading is steady
                    for value in self.pigeon_array:
                        if abs(value - mean) > max_difference:
                            max_difference = abs(value - mean)

                    if max_difference < 0.5:
                        # Seed Pigeon 2 and drivetrain pose rotation once spread is under 0.2 deg
                        self.mt2_seeded = True
                        self.pigeon_array = []
                        self.seed_pigeon(mean)
                        SmartDashboard.putBoolean("mt2_seeded", True)
                    else:
                        # Drop oldest sample and slide the window forward
                        self.pigeon_array.pop(0)

    def seed_pigeon(self, yaw_deg):
        """Sets Pigeon 2 yaw to `yaw_deg`, updates drivetrain pose rotation while keeping X/Y,
        and switches Limelights to mode 4 (INTERNAL_EXTERNAL_ASSIST)."""
        self.drivetrain.pigeon2.set_yaw(yaw_deg)
        current_pose = self.drivetrain.get_state().pose
        seeded_pose = Pose2d(current_pose.translation(), Rotation2d.fromDegrees(yaw_deg))
        self.drivetrain.reset_pose(seeded_pose)
        for name in self.limelight_names:
            self.set_imu_mode(name, 4)

    def _process_mt2(self, name, yaw_rate_deg):
        """Validates the latest MegaTag2 array for `name` and sends X/Y updates to the drivetrain."""
        raw = self.mt2_subscribers[name].get()

        # Limelight botpose arrays contain at least 11 values when populated
        if len(raw) < 11:
            return

        # Unpack X/Y (m), yaw (deg), total latency (ms), tag count, and average tag distance (m)
        x, y, _, _, _, pose_yaw_deg, latency_ms, tag_count, _, avg_dist, _ = raw[:11]

        # Skip if no tags are seen or the robot is spinning too fast (> 360 deg/s)
        if tag_count < 1 or abs(yaw_rate_deg) > 360.0:
            return

        # Compute measurement timestamp in Phoenix 6's current-time clock domain
        now = utils.get_current_time_seconds()
        timestamp = now - (latency_ms / 1000.0)
        vision_pose = Pose2d(Translation2d(x, y), Rotation2d.fromDegrees(pose_yaw_deg))

        # Publish debug/diagnostics telemetry
        SmartDashboard.putNumberArray("Vision Pose", [x, y, pose_yaw_deg])
        SmartDashboard.putNumber("timestamp", timestamp)
        SmartDashboard.putNumber("vision_age_sec", now - timestamp)

        # Large theta std dev (99999999.0) keeps heading on gyro while X/Y (0.7 m) fuse vision
        self.drivetrain.add_vision_measurement(vision_pose, timestamp, (1.2, 1.2, 99999999.0))

#[cite: 10]

### Main Sections at a Glance
#* **`__init__` & `set_imu_mode`:** Sets up NetworkTables subscribers/publishers, `Field2d`, initial IMU mode (`1`), and the seeding timer[cite: 10].
#* **`periodic`:** Publishes drivetrain/Pigeon telemetry, sends gyro yaw/rate to Limelight, calls `_process_mt2`, and runs the 10-sample stability check to seed yaw[cite: 10].
#* **`seed_pigeon`:** Updates Pigeon 2 yaw, resets the drivetrain pose's rotation while preserving `X`/`Y`, and switches Limelight IMU mode to `4`[cite: 10].
#* **`_process_mt2`:** Filters MT2 frames by tag count and angular velocity, offsets latency from `utils.get_current_time_seconds()`, logs diagnostics, and calls `add_vision_measurement`[cite: 10].