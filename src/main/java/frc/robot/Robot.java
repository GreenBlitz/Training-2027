// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.RobotManager;
import frc.robot.hardware.digitalinput.DigitalInputInputsAutoLogged;
import frc.robot.hardware.digitalinput.IDigitalInput;
import frc.robot.hardware.digitalinput.channeled.ChanneledDigitalInput;
import frc.robot.hardware.digitalinput.chooser.ChooserDigitalInput;
import frc.robot.hardware.interfaces.InputSignal;
import frc.robot.hardware.phoenix6.BusChain;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.phoenix6.motors.TalonFXMotor;
import frc.robot.hardware.phoenix6.signal.Phoenix6DoubleSignal;
import frc.robot.hardware.phoenix6.signal.Phoenix6SignalBuilder;
import frc.robot.poseestimator.IPoseEstimator;
import frc.robot.poseestimator.WPILibPoseEstimator.WPILibPoseEstimatorConstants;
import frc.robot.poseestimator.WPILibPoseEstimator.WPILibPoseEstimatorWrapper;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.factories.constants.SwerveConstantsFactory;
import frc.robot.subsystems.swerve.factories.imu.IMUFactory;
import frc.robot.subsystems.swerve.factories.modules.ModulesFactory;
import frc.robot.vision.cameras.limelight.Limelight;
import frc.robot.vision.cameras.limelight.LimelightFilters;
import frc.robot.vision.cameras.limelight.LimelightStdDevCalculations;
import frc.utils.auto.PathPlannerAutoWrapper;
import frc.utils.battery.BatteryUtil;
import frc.robot.hardware.interfaces.IIMU;
import frc.utils.brakestate.BrakeMode;
import frc.utils.brakestate.BrakeStateManager;
import org.littletonrobotics.junction.Logger;

import java.util.List;

import static com.ctre.phoenix6.BaseStatusSignal.getLatencyCompensatedValue;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a "declarative" paradigm, very little robot logic should
 * actually be handled in the {@link RobotManager} periodic methods (other than the scheduler calls). Instead, the structure of the robot
 * (including subsystems, commands, and trigger mappings) should be declared here.
 */
public class Robot {

	public static final RobotType ROBOT_TYPE = RobotType.determineRobotType(false);

	private final Swerve swerve;
	private final IPoseEstimator poseEstimator;
	private final List<Limelight> limelights;
	IDigitalInput DigitalInput;
	 ;
	public TalonFXMotor steer = new TalonFXMotor("steer1",new Phoenix6DeviceID(10),new SysIdRoutine.Config());
	public TalonFXMotor drive = new TalonFXMotor("drive1",new Phoenix6DeviceID(11),new SysIdRoutine.Config());
	SwerveModuleTomer module = new SwerveModuleTomer(drive,steer,getDrivePosition(),getDriveVelocity(),getDriveVoltage(),getDriveCurrent(),getSteerPosition(),getSteerVelocity(),getSteerVoltage(),getSteerCurrent());
	DigitalInputInputsAutoLogged DigitalInput2 = new DigitalInputInputsAutoLogged();

	public Robot() {
		BatteryUtil.scheduleLimiter();
		IIMU imu = IMUFactory.createIMU(RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/Swerve");
		this.swerve = new Swerve(
			SwerveConstantsFactory.create(RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/Swerve"),
			ModulesFactory.create(RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/Swerve"),
			imu,
			IMUFactory.createSignals(imu)
		);
		if(ROBOT_TYPE.isSimulation()){
			DigitalInput = new ChooserDigitalInput("SensorTomer");
		}else {
			DigitalInput = new ChanneledDigitalInput(new DigitalInput(1),new Debouncer(0.1));
		}
		Trigger trigger = new Trigger(()->DigitalInput2.debouncedValue);
		trigger.onTrue(new RunCommand(()->module.movepower(0.1)));
		BrakeStateManager.add(() -> swerve.getModules().setBrake(true), () -> swerve.getModules().setBrake(false));
		this.poseEstimator = new WPILibPoseEstimatorWrapper(
			WPILibPoseEstimatorConstants.WPILIB_POSEESTIMATOR_LOGPATH,
			swerve.getKinematics(),
			swerve.getModules().getWheelPositions(0),
			swerve.getModules().getCurrentStates(),
			swerve.getOrientationFromIMU(),
			swerve.getIMUAccelerationG(),
			swerve.getIMUAbsoluteYaw().getTimestamp()
		);

		this.limelights = List.of();
		limelights.forEach(
			limelight -> limelight.setMT1StdDevsCalculation(
				LimelightStdDevCalculations.getMT1StdDevsCalculation(
					limelight,
					RobotConstants.DEFAULT_TAG_DISTANCE_FACTORS,
					RobotConstants.DEFAULT_STD_DEV_FACTORS,
					RobotConstants.DEFAULT_VISIBLE_TAGS_EXPONENTS,
					RobotConstants.DEFAULT_STD_DEV_ADDITIONS
				)
			)
		);
		limelights.forEach(
			limelight -> limelight.setMT1PoseFilter(
				LimelightFilters.megaTag1Filter(
					limelight,
					timestamp -> poseEstimator.getEstimatedPoseAtTimestamp(timestamp).map(Pose2d::getRotation),
					poseEstimator::isIMUOffsetCalibrated,
					LimelightFilters.DEFAULT_IN_FIELD_TOLERANCE_METERS,
					LimelightFilters.DEFAULT_YAW_AT_ANGLE_TOLERANCE
				)
			)
		);

		swerve.setHeadingSupplier(() -> poseEstimator.getEstimatedPose().getRotation());

		configureBrakeStateChooser();
	}

	public void updateSubsystems() {
		swerve.update();

	}

	public void periodic() {
		BusChain.refreshAll();
		updateSubsystems();
		poseEstimator.updateOdometry(swerve.getAllOdometryData());
		module.updateMotorSim();
		getLimelights().forEach(Limelight::updateHardwareInputs);
		getLimelights().forEach(Limelight::updateMT1);
		getLimelights().forEach(limelight -> limelight.getIndependentRobotPose().ifPresent(poseEstimator::updateVision));
		module.LogCanCoder();
		poseEstimator.log();
		DigitalInput.updateInputs(DigitalInput2);
		DigitalInput2.debouncedValue = true;




		BatteryUtil.logStatus();
		BusChain.logChainsStatuses();
		CommandScheduler.getInstance().run(); // Should be last
	}

	public IPoseEstimator getPoseEstimator() {
		return poseEstimator;
	}

	public Swerve getSwerve() {
		return swerve;
	}

	public List<Limelight> getLimelights() {
		return limelights;
	}

	public PathPlannerAutoWrapper getAutonomousCommand() {
		return new PathPlannerAutoWrapper();
	}

	private void configureBrakeStateChooser() {
		SendableChooser<BrakeMode> brakeStateChooser = new SendableChooser<>();
		brakeStateChooser.setDefaultOption("Brake", BrakeMode.BRAKE);
		brakeStateChooser.addOption("Coast", BrakeMode.COAST);
		SmartDashboard.putData("BrakeState", brakeStateChooser);
		brakeStateChooser.onChange(BrakeStateManager::setBrakeMode);
	}


	public SwerveModuleTomer getModule() {
		return module;
	}

	public void setDebounceValueTrue(){
		DigitalInput2.debouncedValue = true;
	}


	public Phoenix6DoubleSignal getSteerVelocity() {
		return Phoenix6SignalBuilder.build(steer.getDevice().getVelocity(),50, BusChain.ROBORIO);
	}

	public Phoenix6DoubleSignal getSteerPosition() {
		return Phoenix6SignalBuilder.build(
				(StatusSignal<?>) getLatencyCompensatedValue(steer.getDevice().getPosition(), steer.getDevice().getVelocity()),50,BusChain.ROBORIO);
	}

	public Phoenix6DoubleSignal getSteerVoltage() {
		return Phoenix6SignalBuilder.build(
				steer.getDevice().getMotorVoltage(),50,BusChain.ROBORIO);
	}

	public Phoenix6DoubleSignal getSteerCurrent() {
		return Phoenix6SignalBuilder.build(
				steer.getDevice().getStatorCurrent(),50,BusChain.ROBORIO);
	}


	public Phoenix6DoubleSignal getDriveVelocity() {
		return Phoenix6SignalBuilder.build(drive.getDevice().getVelocity(),50, BusChain.ROBORIO);
	}

	public Phoenix6DoubleSignal getDrivePosition() {
		return Phoenix6SignalBuilder.build(
				(StatusSignal<?>) getLatencyCompensatedValue(drive.getDevice().getPosition(), drive.getDevice().getVelocity()),50,BusChain.ROBORIO);

	}

	public Phoenix6DoubleSignal getDriveVoltage() {
		return Phoenix6SignalBuilder.build(
				drive.getDevice().getMotorVoltage(),50,BusChain.ROBORIO);
	}

	public Phoenix6DoubleSignal getDriveCurrent() {
		return Phoenix6SignalBuilder.build(
				drive.getDevice().getStatorCurrent(),50,BusChain.ROBORIO);
	}



}
