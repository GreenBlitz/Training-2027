package frc.robot;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import frc.robot.hardware.MoudleCommandBuilder;
import frc.robot.hardware.TomerMotor;
import frc.robot.hardware.phoenix6.BusChain;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.phoenix6.angleencoder.CANCoderEncoder;
import frc.robot.subsystems.GBSubsystem;
import org.littletonrobotics.junction.Logger;


public class SwerveModuleTomer extends GBSubsystem {
	public TomerMotor drive;
	public TomerMotor steer;
	TalonFXConfiguration driveConfig = new TalonFXConfiguration();
	TalonFXConfiguration steerConfig = new TalonFXConfiguration();
	public static final Rotation2d STEER_POSITION_TOLERANCE = Rotation2d.fromDegrees(2);
	public String Path1;
	public String Path2;
	public CANCoderEncoder CanCoder;
	FeedbackConfigs configs = new FeedbackConfigs();


	public SwerveModuleTomer(Phoenix6DeviceID id1, Phoenix6DeviceID id2, double steergearRation, double driveGearRatio, int CanCoderID) {
		super();
		steerConfig.Slot0.kP = 11;
		steerConfig.Slot0.kD = 0.22;
		steerConfig.Slot0.kS = 0.28;
		steerConfig.Feedback.SensorToMechanismRatio = steergearRation;
		driveConfig.Slot0.kP = 11;
		driveConfig.Slot0.kD = 0.22;
		driveConfig.Slot0.kS = 0.28;
		driveConfig.Feedback.SensorToMechanismRatio = driveGearRatio;

		Path1 = ("drive1");
		Path2 = ("steer1");
		drive = new TomerMotor(id1,driveConfig,CANBus.roboRIO(),driveGearRatio,Path1,driveConfig);
		steer = new TomerMotor(id2,steerConfig, CANBus.roboRIO(),steergearRation,Path2,steerConfig);
		if(Robot.ROBOT_TYPE != RobotType.SIMULATION){
			steerConfig.Feedback.withFusedCANcoder(CanCoder.getDevice());
			steerConfig.Feedback.RotorToSensorRatio = steergearRation;
			steerConfig.Feedback.SensorToMechanismRatio = 1;
			CanCoder = new CANCoderEncoder("TomerModuleCanCoder",new CANcoder(CanCoderID), BusChain.ROBORIO);
			resetSteerByCanCoder();
		}
	}


	MoudleCommandBuilder MoudleCommandBuilder = new MoudleCommandBuilder(this);

	public void SwitchDierctionSwerve() {
		steer.SwitchDierction();
		drive.SwitchDierction();
	}



	public void setvoltage(double vol) {
		steer.setvoltage(vol);
		drive.setvoltage(vol);
	}

	public void modeSwitcher(NeutralModeValue mode) {
		steer.mode_switcher(mode);
		drive.mode_switcher(mode);
	}

	public void stopModule() {
		steer.stop();
		drive.stop();
	}
	

	public Boolean checkDegrees(Rotation2d rotations, TomerMotor motor) {
		return MathUtil.isNear(rotations.getDegrees(), motor.getPosition().getRotations(), STEER_POSITION_TOLERANCE.getRotations());
	}
	public Boolean checkRotations(Rotation2d rotations, TomerMotor motor) {
		return MathUtil.isNear(rotations.getDegrees(), motor.getPosition().getRotations(), STEER_POSITION_TOLERANCE.getRotations());
	}

	public void manualDriving(double x, double y) {
		double rads = Math.atan2(x, y);
		RunCommand command2 = new RunCommand(this::move, this);
		command2.until(() -> checkDegrees(Rotation2d.fromRadians(rads), steer));
		double power = Math.sqrt(Math.abs((x * x) + (y * y)));
		setvoltage(11 / power);
	}

	public void move(){
		drive.move(0.5);
	}
	

	public void stop() {
		InstantCommand command1;
		command1 = new InstantCommand(this::stopModule);
		setDefaultCommand(command1);
	}

	public void movepower(double power) {
		drive.move(power);
	}

	@Override
	public void subsystemPeriodic() {
		Logger.recordOutput(Path1 + "/velocity", drive.get_velocity());
		Logger.recordOutput(Path1 + "/driveVoltage", drive.getVoltage());
		Logger.recordOutput(Path1 + "/position", drive.getPosition());
		Logger.recordOutput(Path2 + "/velocity", steer.get_velocity());
		Logger.recordOutput(Path2 + "/driveVoltage", steer.getVoltage());
		Logger.recordOutput(Path2 + "/position", steer.getPosition());

	}

	public void DriveDistanceCommand(Rotation2d degrees, Rotation2d rotations) {
			steerToAngle(degrees);
			drive.MoveRotations(rotations);
	}

	public void brake(NeutralModeValue brake) {
		steer.mode_switcher(brake);
		drive.mode_switcher(brake);
	}

	public void powerDriveCommand(double power) {
		movepower(power);
	}

	public void steerToAngle(Rotation2d degrees) {
		steer.moveToPosition(degrees);
	}

	public void rotations_pid(Rotation2d rotations) {
		drive.moveToPosition(rotations);
	}
	public void testing1(){
		drive.MoveRotations(Rotation2d.fromRotations(2.0));
	}

	public void fullCircleDrive() {
		steer.movedegrees(Rotation2d.fromDegrees(90));
		drive.MoveRotations(Rotation2d.fromRotations(2.0));
	}

	@Override
	public String getLogPath() {
		return "ModulecurrentCommand";
	}

	public TomerMotor getDrive() {
		return drive;
	}

	public TomerMotor getSteer() {
		return steer;
	}

	public MoudleCommandBuilder getCommandBuilder() {
		return MoudleCommandBuilder;
	}

	public void posToZero(){
		drive.set_pos(0);
		steer.set_pos(0);
	}
	public void updateMotorSim(){
		drive.updateMotor();
		steer.updateMotor();
	}

	public void LogCanCoder(){
		if (CanCoder == null) return;
		String CanLogPath = "CanCoder1";
		Logger.recordOutput(CanLogPath+"AbsloutePosition",CanCoder.getDevice().getAbsolutePosition().getValueAsDouble());
		Logger.recordOutput(CanLogPath+"Voltage",CanCoder.getDevice().getSupplyVoltage().getValueAsDouble());
		Logger.recordOutput(CanLogPath+"Velocity",CanCoder.getDevice().isConnected());
		Logger.recordOutput(CanLogPath+"Position",CanCoder.getDevice().getPosition().getValueAsDouble());

	}

	public void resetSteerByCanCoder(){
		double pos = CanCoder.getDevice().getAbsolutePosition().getValueAsDouble();
		steer.set_pos(pos);
	}

	public void setSteerbyCanCoder(){
		configs.withFusedCANcoder(CanCoder.getDevice());
		steer.getMotor().getConfigurator().apply(configs);
	}
	}



