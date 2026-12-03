package frc.robot.hardware;

import com.ctre.phoenix6.configs.ExternalFeedbackConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.math.geometry.Rotation2d;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.RobotConstants;
import frc.robot.hardware.mechanisms.wpilib.SimpleMotorSimulation;
import frc.robot.hardware.phoenix6.angleencoder.CANCoderEncoder;
import frc.utils.battery.BatteryUtil;
import org.littletonrobotics.junction.Logger;

import static com.ctre.phoenix6.BaseStatusSignal.getLatencyCompensatedValueAsDouble;

public class TomerMotor {

	private final TalonFX motor;
	private InvertedValue clockwisePositive = InvertedValue.Clockwise_Positive;
	private InvertedValue counterClockwise_Positive = null;
	private final PositionVoltage pid_thing = new PositionVoltage(0);
	String path = "motor1";
	TalonFXConfiguration config = new TalonFXConfiguration();
	TalonFXSimState motorSimState;
	SimpleMotorSimulation simpleMotorSimulation;


	public TomerMotor(int id, TalonFXConfiguration config,CANBus canBus,double geatRatio) {
		this.motor = new TalonFX(id, CANBus.roboRIO());
		motor.getConfigurator().apply(config);
		motor.optimizeBusUtilization(RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ);
		motorSimState = motor.getSimState();
		motorSimState.setSupplyVoltage(BatteryUtil.DEFAULT_VOLTAGE);
		simpleMotorSimulation = new SimpleMotorSimulation(new DCMotorSim(
				LinearSystemId.createDCMotorSystem(
						DCMotor.getKrakenX60Foc(1),0.000001,geatRatio),
				DCMotor.getKrakenX60Foc(1)));
	}

	public void motorMoveHalfSpeed() {
		motor.set(0.5);
	}

	public void movetenthSpeed() {
		motor.set(-0.1);
	}

	public void stop() {
		motor.stopMotor();
	}

	public double getAcelertion() {
		StatusSignal<AngularAcceleration> acl = motor.getAcceleration();
		return acl.getValueAsDouble();
	}

	public Rotation2d get_velocity() {
		StatusSignal<AngularVelocity> vel = motor.getVelocity();
		double double_vel = (vel.getValueAsDouble() * 360);
		return Rotation2d.fromDegrees(double_vel);
	}

	public Rotation2d getPosition() {
		double rotations = getLatencyCompensatedValueAsDouble(motor.getPosition(), motor.getVelocity());
		return Rotation2d.fromRotations(rotations);
	}

	public double getVoltage() {
		StatusSignal<Voltage> vol = motor.getMotorVoltage();
		return vol.getValueAsDouble();
	}

	public double getCurrent() {
		StatusSignal<Current> current = motor.getStatorCurrent();
		return current.getValueAsDouble();
	}

	public void logger() {
		Logger.recordOutput(path + "/current", getCurrent());
		Logger.recordOutput(path + "/VOL", getVoltage());
		Logger.recordOutput(path + "/VEL", get_velocity());
		Logger.recordOutput(path + "/POSITION", getPosition());
		Logger.recordOutput(path + "/ACL", getAcelertion());
		connected();
	}

	public void SwitchDierction() {
		if (clockwisePositive == null) {
			counterClockwise_Positive = null;
			clockwisePositive = InvertedValue.Clockwise_Positive;
			config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
			motor.getConfigurator().apply(config);
		} else if (counterClockwise_Positive == null) {
			clockwisePositive = null;
			counterClockwise_Positive = InvertedValue.CounterClockwise_Positive;
			config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
			motor.getConfigurator().apply(config);
		}
	}

	public void connected() {
		Logger.recordOutput(path + "/connected", motor.isConnected());
	}

	public void mode_switcher(NeutralModeValue mode) {
		config.MotorOutput.NeutralMode = mode;
		motor.getConfigurator().apply(config);
	}

	public void set_pos(double pos) {
		motor.setPosition(pos);
	}

	public void pid_misson2(double target) {
		motor.setControl(pid_thing.withPosition(target));
	}

	public void setvoltage(double vol) {
		motor.setVoltage(vol);
	}

	public void move(double power) {
		motor.set(power);
	}

	public TalonFX getMotor1() {
		return motor;
	}

	public void moveToPosition(Rotation2d rotation) {
		motor.setControl(pid_thing.withPosition(rotation.getRotations()));
	}

	public void MoveRotations(Rotation2d rotations){
		double current = getPosition().getRotations();
		motor.setControl(pid_thing.withPosition(current +rotations.getRotations()));
	}
	public void movedegrees(Rotation2d degrees){
		double current = getPosition().getDegrees();
		motor.setControl(pid_thing.withPosition(current+degrees.getRotations()));
	}
	public void updateMotor() {
		simpleMotorSimulation.setInputVoltage(motorSimState.getMotorVoltage());
		motorSimState.setRawRotorPosition(simpleMotorSimulation.getRotorPosition().getRotations());
		motorSimState.setRotorVelocity(simpleMotorSimulation.getRotorVelocityRPS().getRotations());
		simpleMotorSimulation.updateMotor();

	}

	public TalonFX getMotor(){
		return motor;
	}



}
