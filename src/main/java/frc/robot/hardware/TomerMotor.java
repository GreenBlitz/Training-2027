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
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.RobotConstants;
import frc.robot.hardware.interfaces.IFeedForwardRequest;
import frc.robot.hardware.mechanisms.wpilib.SimpleMotorSimulation;
import frc.robot.hardware.phoenix6.Phoenix6Device;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.phoenix6.angleencoder.CANCoderEncoder;
import frc.robot.hardware.phoenix6.motors.TalonFXMotor;
import frc.robot.hardware.phoenix6.request.Phoenix6FeedForwardRequest;
import frc.robot.hardware.phoenix6.request.Phoenix6Request;
import frc.robot.hardware.phoenix6.request.Phoenix6RequestBuilder;
import frc.utils.battery.BatteryUtil;
import org.littletonrobotics.junction.Logger;

import static com.ctre.phoenix6.BaseStatusSignal.getLatencyCompensatedValueAsDouble;

public class TomerMotor {

	public final TalonFXMotor motor;
	private InvertedValue clockwisePositive = InvertedValue.Clockwise_Positive;
	private InvertedValue counterClockwise_Positive = null;
	private final PositionVoltage pid_thing = new PositionVoltage(0);
	String path;
	TalonFXConfiguration config = new TalonFXConfiguration();
	TalonFXSimState motorSimState;
	SimpleMotorSimulation simpleMotorSimulation;


	public TomerMotor(Phoenix6DeviceID id,TalonFXConfiguration configuration, CANBus canBus, double geatRatio, String logpath,TalonFXConfiguration config) {
		path = logpath;
		this.motor = new TalonFXMotor(path,id,new SysIdRoutine.Config(),simpleMotorSimulation);
		motor.applyConfiguration(configuration);
		motor.getDevice().optimizeBusUtilization(RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ);
		motorSimState.setSupplyVoltage(BatteryUtil.DEFAULT_VOLTAGE);
		simpleMotorSimulation = new SimpleMotorSimulation(new DCMotorSim(
				LinearSystemId.createDCMotorSystem(
						DCMotor.getKrakenX60Foc(1),0.000001,geatRatio),
				DCMotor.getKrakenX60Foc(1)));
	}

	public void motorMoveHalfSpeed() {
		motor.getDevice().set(0.5);
	}

	public void movetenthSpeed() {
		motor.getDevice().set(-0.1);
	}

	public void stop() {
		motor.getDevice().stopMotor();
	}

	public double getAcelertion() {
		StatusSignal<AngularAcceleration> acl = motor.getDevice().getAcceleration();
		return acl.getValueAsDouble();
	}

	public Rotation2d get_velocity() {
		StatusSignal<AngularVelocity> vel = motor.getDevice().getVelocity();
		double double_vel = (vel.getValueAsDouble() * 360);
		return Rotation2d.fromDegrees(double_vel);
	}

	public Rotation2d getPosition() {
		double rotations = getLatencyCompensatedValueAsDouble(motor.getDevice().getPosition(), motor.getDevice().getVelocity());
		return Rotation2d.fromRotations(rotations);
	}

	public double getVoltage() {
		StatusSignal<Voltage> vol = motor.getDevice().getMotorVoltage();
		return vol.getValueAsDouble();
	}

	public double getCurrent() {
		StatusSignal<Current> current = motor.getDevice().getStatorCurrent();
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
			motor.applyConfiguration(config);
		} else if (counterClockwise_Positive == null) {
			clockwisePositive = null;
			counterClockwise_Positive = InvertedValue.CounterClockwise_Positive;
			config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
			motor.applyConfiguration(config);		}
	}

	public void connected() {
		Logger.recordOutput(path + "/connected", motor.isConnected());
	}

	public void mode_switcher(NeutralModeValue mode) {
		config.MotorOutput.NeutralMode = mode;
		motor.applyConfiguration(config);
	}

	public void set_pos(double pos) {
		motor.resetPosition(Rotation2d.fromDegrees(pos));
	}

	public void pid_misson2(double target) {
		IFeedForwardRequest request = createPidRequest(new PositionVoltage(target));
		motor.applyRequest(request);
	}

	public void setvoltage(double vol) {
		motor.getDevice().setVoltage(vol);
	}

	public void move(double power) {
		motor.getDevice().set(power);
	}

	public void moveToPosition(Rotation2d rotation) {
		motor.applyRequest(createPidRequest(new PositionVoltage(rotation.getRotations())));
	}

	public void MoveRotations(Rotation2d rotations){
		double current = getPosition().getRotations();
		motor.applyRequest(createPidRequest(pid_thing.withPosition(current + rotations.getRotations())));
	}
	public void movedegrees(Rotation2d degrees){
		double current = getPosition().getDegrees();
		motor.applyRequest(createPidRequest(pid_thing.withPosition(current+degrees.getRotations())));
	}
	public void updateMotor() {
		motor.updateSimulation();
	}

	public TalonFX getMotor(){
		return motor.getDevice();
	}

	public IFeedForwardRequest createPidRequest(PositionVoltage positionVoltage){
		  IFeedForwardRequest positionrequest = new Phoenix6RequestBuilder().build(positionVoltage,0,true);
		  return positionrequest;
	}




}
