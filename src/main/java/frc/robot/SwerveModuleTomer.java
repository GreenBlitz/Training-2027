package frc.robot;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import frc.robot.hardware.MoudleCommandBuilder;
import frc.robot.hardware.TomerMotor;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.InputSignal;
import frc.robot.hardware.mechanisms.wpilib.SimpleMotorSimulation;
import frc.robot.hardware.phoenix6.angleencoder.CANCoderEncoder;
import frc.robot.hardware.phoenix6.request.Phoenix6FeedForwardRequest;
import frc.robot.hardware.phoenix6.request.Phoenix6RequestBuilder;
import frc.robot.subsystems.GBSubsystem;
import org.littletonrobotics.junction.Logger;

import static com.ctre.phoenix6.BaseStatusSignal.getLatencyCompensatedValue;


public class SwerveModuleTomer extends GBSubsystem {
	public ControllableMotor drive;
	public ControllableMotor steer;
	public static final Rotation2d STEER_POSITION_TOLERANCE = Rotation2d.fromDegrees(2);
	public String Path1;
	public String Path2;
	public CANCoderEncoder CanCoder;
	FeedbackConfigs configs = new FeedbackConfigs();
	private final Phoenix6FeedForwardRequest pid_thing;
	SimpleMotorSimulation driveSim;
	SimpleMotorSimulation steerSim;
	InputSignal<Double> steerPosition;
	InputSignal<Double> steerVelocity;
	InputSignal<Double> SteerVoltage;
	InputSignal<Double> steerCurrent;
	InputSignal<Double> drivePosition;
	InputSignal<Double> driveVelocity;
	InputSignal<Double> driveVoltage;
	InputSignal<Double> driveCurrent;


	public SwerveModuleTomer(ControllableMotor drive,
							 ControllableMotor steer,
							 InputSignal<Double> drivePosition,
							 InputSignal<Double> driveVelocity,
							 InputSignal<Double> driveVoltage,
							 InputSignal<Double> driveCurrent,
							 InputSignal<Double> steerPosition,
							 InputSignal<Double> steerVelocity,
							 InputSignal<Double> steerVoltage,
							 InputSignal<Double> steerCurrent) {
		super();
		this.steer = steer;
		this.drive = drive;
		Path1 = ("drive1");
		Path2 = ("steer1");
		this.pid_thing = Phoenix6RequestBuilder.build(new PositionVoltage(0), 0, true);
		this.steerPosition = steerPosition;
		this.steerVelocity = steerVelocity;
		this.SteerVoltage = steerVoltage;
		this.steerCurrent = steerCurrent;
		this.drivePosition = drivePosition;
		this.driveVelocity = driveVelocity;
		this.driveVoltage = driveVoltage;
		this.driveCurrent = driveCurrent;

	}


	MoudleCommandBuilder MoudleCommandBuilder = new MoudleCommandBuilder(this);

	public void SwitchDierctionSwerve() {

	}


	public void setvoltage(double vol) {
		steer.setPower(vol);
		drive.setPower(vol);
	}

	public void modeSwitcher(boolean brake) {
		steer.setBrake(brake);
		drive.setBrake(brake);
	}

	public void stopModule() {
		steer.stop();
		drive.stop();
	}


	public Boolean checkDegrees(Rotation2d rotations) {
		return MathUtil.isNear(rotations.getDegrees(), steerPosition.getLatestTimedValue().getTimestamp(), STEER_POSITION_TOLERANCE.getRotations());
	}

	public Boolean checkRotations(Rotation2d rotations, TomerMotor motor) {
		return MathUtil.isNear(rotations.getDegrees(), motor.getPosition().getLatestValue(), STEER_POSITION_TOLERANCE.getRotations());
	}

	public void manualDriving(double x, double y) {
		double rads = Math.atan2(x, y);
		RunCommand command2 = new RunCommand(this::move, this);
		command2.until(() -> checkDegrees(Rotation2d.fromRadians(rads)));
		double power = Math.sqrt(Math.abs((x * x) + (y * y)));
		setvoltage(11 / power);
	}

	public void move() {
		drive.setPower(0.5);
	}


	public void stop() {
		InstantCommand command1;
		command1 = new InstantCommand(this::stopModule);
		setDefaultCommand(command1);
	}

	public void movepower(double power) {
		drive.setPower(power);
	}

	@Override
	public void subsystemPeriodic() {


	}

	public void DriveDistanceCommand(Rotation2d degrees, Rotation2d rotations) {
		steerToAngle(degrees);
		moveRotationsDrive(rotations);
	}

	public void brake(boolean brake) {
		steer.setBrake(brake);
		drive.setBrake(brake);
	}

	public void powerDriveCommand(double power) {
		movepower(power);
	}

	public void steerToAngle(Rotation2d degrees) {
		steer.applyRequest(pid_thing.withSetPoint(degrees));
	}

	public void rotations_pid(Rotation2d rotations) {
		drive.applyRequest(pid_thing.withSetPoint(rotations));
	}

	public void testing1() {
		moveRotationsDrive(Rotation2d.fromRotations(2.0));
	}

	public void fullCircleDrive() {
		moveRotationsSteer(Rotation2d.fromDegrees(90));
		moveRotationsDrive(Rotation2d.fromRotations(2.0));
	}

	@Override
	public String getLogPath() {
		return "ModulecurrentCommand";
	}

	public ControllableMotor getDrive() {
		return drive;
	}

	public ControllableMotor getSteer() {
		return steer;
	}

	public MoudleCommandBuilder getCommandBuilder() {
		return MoudleCommandBuilder;
	}

	public void posToZero() {
		drive.resetPosition(Rotation2d.fromRadians(0));
		steer.resetPosition(Rotation2d.fromRadians(0));
	}

	public void updateMotorSim() {
		drive.updateSimulation();
		steer.updateSimulation();
	}

	public void LogCanCoder() {
		if (CanCoder == null) return;
		String CanLogPath = "CanCoder1";
		Logger.recordOutput(CanLogPath + "AbsloutePosition", CanCoder.getDevice().getAbsolutePosition().getValueAsDouble());
		Logger.recordOutput(CanLogPath + "Voltage", CanCoder.getDevice().getSupplyVoltage().getValueAsDouble());
		Logger.recordOutput(CanLogPath + "Velocity", CanCoder.getDevice().isConnected());
		Logger.recordOutput(CanLogPath + "Position", CanCoder.getDevice().getPosition().getValueAsDouble());

	}

	public void resetSteerByCanCoder() {
		double pos = CanCoder.getDevice().getAbsolutePosition().getValueAsDouble();
		steer.resetPosition(Rotation2d.fromRadians(pos));
	}

	public void setSteerbyCanCoder() {
		configs.withFusedCANcoder(CanCoder.getDevice());
	}
	public void moveRotationsSteer(Rotation2d rotation2d){
		double target = rotation2d.getRotations() + steerPosition.getLatestValue();
		steer.applyRequest(pid_thing.withSetPoint(Rotation2d.fromRotations(target)));

	}

	public void moveRotationsDrive(Rotation2d rotation2d){
		double target = rotation2d.getRotations() + drivePosition.getLatestValue();
		drive.applyRequest(pid_thing.withSetPoint(Rotation2d.fromRotations(target)));

	}

	public void SteerMoveToPosition(Rotation2d target){
		steer.applyRequest(pid_thing.withSetPoint(target));
	}

	public void driveMoveToPosition(Rotation2d target){
		drive.applyRequest(pid_thing.withSetPoint(target));
	}

	public void updateSignals(){
		steer.updateInputs(steerCurrent,steerPosition,steerVelocity,steerCurrent);
		drive.updateInputs(steerCurrent,steerPosition,steerVelocity,steerCurrent);
	}

	public void updateSimultion(){
		steer.updateSimulation();
		drive.updateSimulation();
	}

}



