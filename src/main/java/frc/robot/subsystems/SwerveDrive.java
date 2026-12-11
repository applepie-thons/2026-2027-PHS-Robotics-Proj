package frc.robot.subsystems;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ConfigConsts;
import frc.robot.Constants.DriveConsts;
import frc.robot.simulation.PigeonWithSim;
import frc.robot.Constants.SimConsts;
import edu.wpi.first.wpilibj.RobotBase;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;

public class SwerveDrive extends SubsystemBase
{

    public double kP = 5.0;
    public PIDController turn_pid = new PIDController(2.8, 5.0, 0);
    public PIDController turn_pid_d_pad = new PIDController(1.2, 0, 0);
    public PIDController turn_pid_for_moving = new PIDController(2.8, 5.0, 0);
    public PIDController move_pid = new PIDController(2.0, 5.0, 0);

    // Shortened names for convenience:
    // * lf: left-front
    // * rf: right-front
    // * lb: left-back
    // * rb: right-back
    public final SwerveModule lfModule = new SwerveModule(
            "lf",
            ConfigConsts.lfSpeedMotorId,
            ConfigConsts.lfDirectionMotorId,
            ConfigConsts.lfEncoderId,
            ConfigConsts.reverseLfSpeedMotor,
            ConfigConsts.reverseLfDirectionMotor,
            ConfigConsts.reverseLfEncoder,
            ConfigConsts.reverseLfSpeedEncoder);

    public final SwerveModule rfModule = new SwerveModule(
            "rf",
            ConfigConsts.rfSpeedMotorId,
            ConfigConsts.rfDirectionMotorId,
            ConfigConsts.rfEncoderId,
            ConfigConsts.reverseRfSpeedMotor,
            ConfigConsts.reverseRfDirectionMotor,
            ConfigConsts.reverseRfEncoder,
            ConfigConsts.reverseRfSpeedEncoder);

    public final SwerveModule lbModule = new SwerveModule(
            "lb",
            ConfigConsts.lbSpeedMotorId,
            ConfigConsts.lbDirectionMotorId,
            ConfigConsts.lbEncoderId,
            ConfigConsts.reverseLbSpeedMotor,
            ConfigConsts.reverseLbDirectionMotor,
            ConfigConsts.reverseLbEncoder,
            ConfigConsts.reverseLbSpeedEncoder);

    public final SwerveModule rbModule = new SwerveModule(
            "rb",
            ConfigConsts.rbSpeedMotorId,
            ConfigConsts.rbDirectionMotorId,
            ConfigConsts.rbEncoderId,
            ConfigConsts.reverseRbSpeedMotor,
            ConfigConsts.reverseRbDirectionMotor,
            ConfigConsts.reverseRbEncoder,
            ConfigConsts.reverseRbSpeedEncoder);

    public AHRS navxMxp = new AHRS(NavXComType.kMXP_SPI);

    // We don't actually have a CTRE Pigeon (though we might in the future; we'll
    // see how good the SystemCore's gyro is). Instantiate one here anyways purely
    // for simulation purposes.
    public PigeonWithSim pigeon = new PigeonWithSim(
        "gyro", SimConsts.pigeonCanId, () -> angularVelocityRadPerSec());

    // For visualizing Swerve modules in AdvantageScope.
    private final StructArrayPublisher<SwerveModuleState> swerveModuleStatePublisher =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("SmartDashboard/SwerveStates", SwerveModuleState.struct)
          .publish();

    private final StructPublisher<Rotation2d> rotationPublisher =
      NetworkTableInstance.getDefault()
          .getStructTopic("RobotRotation", Rotation2d.struct)
          .publish();

    private final StructPublisher<Pose2d> posePublisher =
      NetworkTableInstance.getDefault()
          .getStructTopic("Pose2d", Pose2d.struct)
          .publish();

    // odometry for simulation
    private SwerveDrivePoseEstimator m_swerveOdometryEstimator = new SwerveDrivePoseEstimator(
        DriveConsts.driveKinematics, gyroRotation2d(), getModulePositions(), new Pose2d(0, 0, new Rotation2d()));

    private Pose2d m_pose = new Pose2d();

    private Field2d m_field = new Field2d();

    public SwerveDrive()
    {
        ResetGyro();

        UpdateTurnPIDController(turn_pid, 0.035);
        UpdateTurnPIDController(turn_pid_for_moving, 0.035);
        UpdateTurnPIDController(turn_pid_d_pad, 2);

        move_pid.setIZone(0.2);

    };

    public SwerveModuleState[] getModuleStates() {
        return new SwerveModuleState[] {
            lfModule.getModuleState(),
            rfModule.getModuleState(),
            lbModule.getModuleState(),
            rbModule.getModuleState()
        };
    }

    public SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] {
            lfModule.getModulePosition(),
            rfModule.getModulePosition(),
            lbModule.getModulePosition(),
            rbModule.getModulePosition()
        };
    }

    public double angularVelocityRadPerSec() {
        ChassisSpeeds chassisSpeeds =
            DriveConsts.driveKinematics.toChassisSpeeds(getModuleStates());
        return chassisSpeeds.omegaRadiansPerSecond;
    }

    public void ResetGyro()
    {
        // Calibrate the the NavXMXP in a separate thread, so that it doesn't block other initialization.
        new Thread(() ->  {
            try
            {
                Thread.sleep(1000);
                navxMxp.reset();

                //initialize after gyro is reset, because it needs the gyro position for initialization
                // odometry = new SwerveDriveOdometry(DriveConsts.driveKinematics, gyroRotation2d(), getModulePositions());
            } catch (Exception e) {}
        }).start();
    }

    public Rotation2d gyroRotation2d() {
        if (RobotBase.isSimulation()) {
            return Rotation2d.fromDegrees(pigeon.getYaw().getValueAsDouble());
        }
        return navxMxp.getRotation2d();
    }

    public void UpdateTurnPIDController(PIDController pid, double errorTolerance)
    {
        pid.enableContinuousInput(-Math.PI, Math.PI);
        pid.setTolerance(errorTolerance);
        pid.setIZone(Math.toRadians(15));
    };

    public void SetKP(double newKP)
    {
        kP = newKP;
        move_pid.setI(kP);
    }

    // In WPILib's FRC robot coordinate system for swerve, supposedly:
    //     ** +X points forward         **, and
    //     ** +Y points left            **, and
    //     ** turnSpeed is CCW positive **
    //
    // In practice, I see that
    //     ** +X points forward (matches expected behavior) **, and
    //     ** +Y points right                               **, and that
    //     ** turnSpeed is CCW negative.                    **
    //
    // This sort of error is usually caused by the SwerveDriveKinematics object
    // (defined in Constants.java) is inconsistent with the module state which
    // we pass to each setDesiredState() call. But, they are set correctly as
    // far as I can tell, so I'm not sure why we see this discrepency in behavior.
    //
    // Things still work as far as I can tell despite this, so keep this as-is.
    public void SetModules(double xSpeed, double ySpeed, double turnSpeed)
    {
        SmartDashboard.putNumber("turn speed", turnSpeed); // used to test simulation turn superspeed
        // NOTE: The angle that "getRotation2d()" returns is CCW positive.
        Rotation2d gyroAngle = gyroRotation2d();
        ChassisSpeeds chassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, turnSpeed, gyroAngle);

        SwerveModuleState[] moduleStates = DriveConsts.driveKinematics.toSwerveModuleStates(chassisSpeeds);
        SwerveDriveKinematics.desaturateWheelSpeeds(moduleStates, DriveConsts.maxMetersPerSecToMotorSpeed);

        boolean ignoreLowSpeed = true;
        lfModule.setDesiredState(moduleStates[0], ignoreLowSpeed);
        rfModule.setDesiredState(moduleStates[1], ignoreLowSpeed);
        lbModule.setDesiredState(moduleStates[2], ignoreLowSpeed);
        rbModule.setDesiredState(moduleStates[3], ignoreLowSpeed);

        // odometry.update(gyroRotation2d(), getModulePositions());
    }

    public void SetWheelsToAngle(double angleRadians)
    {
        double speed = 0;
        Rotation2d rot2d = new Rotation2d(angleRadians);
        SwerveModuleState swerveModuleState = new SwerveModuleState(speed, rot2d);

        boolean ignoreLowSpeed = false;
        lfModule.setDesiredState(swerveModuleState, ignoreLowSpeed);
        rfModule.setDesiredState(swerveModuleState, ignoreLowSpeed);
        lbModule.setDesiredState(swerveModuleState, ignoreLowSpeed);
        rbModule.setDesiredState(swerveModuleState, ignoreLowSpeed);

        // odometry.update(gyroRotation2d(), getModulePositions());
    }

    public void StopModules()
    {
        lfModule.stop();
        rfModule.stop();
        lbModule.stop();
        rbModule.stop();

        // odometry.update(gyroRotation2d(), getModulePositions());
    }

    public boolean TurnToDegree(double degree, double errorTolerance)
    {
        if (errorTolerance > 0) turn_pid.setTolerance(Math.toRadians(errorTolerance));

        double currentRadians = -gyroRotation2d().getRadians();
        double output = turn_pid.calculate(currentRadians, Math.toRadians(degree - 180));

        SmartDashboard.putNumber("PID Output", output);
        SmartDashboard.putNumber("PID Error", turn_pid.getError());

        if (turn_pid.atSetpoint())
        {
            SetModules(0.0, 0.0, 0.0);
            return true;
        }

        SetModules(0.0, 0.0, output);
        return false;
    }

    // ------- Radian Functions -------- //
    public double DegToRad(double deg) { return deg * (Math.PI/180); }

    @Override
    public void periodic() {
        swerveModuleStatePublisher.set(getModuleStates());
        rotationPublisher.set(gyroRotation2d());

        m_pose = m_swerveOdometryEstimator.update(gyroRotation2d(), getModulePositions());
        // put into dashboard for simulation
        m_field.setRobotPose(m_pose);
        SmartDashboard.putData(m_field);

        posePublisher.set(m_pose);
    }

    public void resetSpeedEncoders() {
		lfModule.resetSpeedEncoder();
		rfModule.resetSpeedEncoder();
		lbModule.resetSpeedEncoder();
		rbModule.resetSpeedEncoder();
	}
}
