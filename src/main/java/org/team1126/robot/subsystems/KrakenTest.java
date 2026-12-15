package org.team1126.robot.subsystems;

import java.util.function.DoubleSupplier;

import org.team1126.lib.tunable.TunableTable;
import org.team1126.lib.tunable.Tunables;
import org.team1126.lib.tunable.Tunables.TunableDouble;
import org.team1126.lib.util.command.GRRSubsystem;
import org.team1126.lib.util.vendors.PhoenixUtil;

import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

public final class KrakenTest extends GRRSubsystem {

    private static final TunableTable tunables = Tunables.getNested("kraken");

    private final TunableDouble motorPosition;
    private final TalonFX motor;
    private final VelocityTorqueCurrentFOC motorVelocityControl;

    private static enum State {
        VELOCITY_SLOW(10),
        VELOCITY_MEDIUM(20),
        VELOCITY_FAST(30);

        private final TunableDouble motorVelocity;

        private State(final double motorVelocity) {
            this.motorVelocity = tunables.value("motorVelocity/" + name(), motorVelocity);
        }
    }

    public KrakenTest() {
        motor = new TalonFX(15); // or the name your CTRE docs use for the roboRIO bus
        // this.motorVelocity = tunables.value("velocity", 1.00);
        this.motorPosition = tunables.value("position", 999999999999.0);

        configureMotor();

        PhoenixUtil.run(() -> ParentDevice.optimizeBusUtilizationForAll(15, motor));

        motorVelocityControl = new VelocityTorqueCurrentFOC(0.0);
        motorVelocityControl.UpdateFreqHz = 0.0;

        tunables.add("Motor", motor);
        tunables.add("Velocity Control", motorVelocityControl);

        State.VELOCITY_SLOW.motorVelocity.get();
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Motor Velocity", State.VELOCITY_SLOW.motorVelocity.get());
        SmartDashboard.putNumber("Current Velocity", motor.getVelocity().getValueAsDouble());
        SmartDashboard.putNumber("Motor Position", motor.getPosition().getValueAsDouble());
        SmartDashboard.putBoolean("At Target", motor.getMotionMagicAtTarget().getValue());
    }

    public Command slowSpin() {
        return runState(State.VELOCITY_SLOW).withName("Kraken.slow()");
    }

    public Command mediumSpin() {
        return runState(State.VELOCITY_MEDIUM).withName("Kraken.medium()");
    }

    public Command fastSpin() {
        return runState(State.VELOCITY_FAST).withName("Kraken.fast()");
    }

    private Command runState(State state) {
        return commandBuilder("Kraken.runState()")
                .onExecute(() -> {
                    // var maxVelocity = new MotionMagicVoltage(state.motorVelocity.get());
                    motorVelocityControl.withVelocity(state.motorVelocity.get());

                    motor.setControl(motorVelocityControl);
                })
                .onEnd(() -> {
                    motor.stopMotor();
                });
    }

    public Command spinMotor(DoubleSupplier distanceSpeed) {
        return commandBuilder("Intake.runState()")
                .onExecute(() -> {
                    // var maxVelocity = new MotionMagicVelocityVoltage().
                    // .withAcceleration(100);

                    motor.setControl(new DutyCycleOut(distanceSpeed.getAsDouble()));
                    // SmartDashboard.putNumber("Current Acceleration", motor.getAcceleration().getValueAsDouble());
                    // motorVelocityControl.withVelocity(motorVelocity.get());
                    // if (Math.abs(motorVelocityControl.Velocity) > 1e-6) {
                    // motor.setControl(motorVelocityControl);
                    // } else {
                    // motor.stopMotor();
                    // }
                })
                .onEnd(() -> {
                    motor.stopMotor();
                });
    }

    public Command positionMotor() {
        return commandBuilder("Intake.runState()")
                .onExecute(() -> {
                    var maxVelocity = new MotionMagicVoltage(motorPosition.get());

                    motor.setControl(maxVelocity);

                    // motorVelocityControl.withVelocity(motorVelocity.get());
                    // if (Math.abs(motorVelocityControl.Velocity) > 1e-6) {
                    // motor.setControl(motorVelocityControl);
                    // } else {
                    // motor.stopMotor();
                    // }
                })
                .onEnd(() -> {
                    motor.stopMotor();
                });
    }

    public void applyOrchestra(Orchestra orchestra) {
        orchestra.addInstrument(motor);
    }

    public void zeroMotorPosition() {
        // Phoenix 6 position units are rotations
        PhoenixUtil.run(() -> motor.setPosition(0.0));
    }

    // Optional: command wrapper so you can bind it to a button
    public Command zeroMotorPositionCommand() {
        return commandBuilder("KrakenTest.zeroMotorPosition()")
                .onInitialize(() -> PhoenixUtil.run(() -> motor.setPosition(0.0)));
    }

    private void configureMotor() {
        final TalonFXConfiguration config = new TalonFXConfiguration();

        config.CurrentLimits.StatorCurrentLimit = 180.0;
        config.CurrentLimits.SupplyCurrentLimit = 70.0;
        config.CurrentLimits.SupplyCurrentLowerTime = 0.0;

        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        config.Slot0.kP = 0.10;
        config.Slot0.kI = 0.0;
        config.Slot0.kD = 0.0;
        config.Slot0.kG = 0.0;
        config.Slot0.kS = 0.0;
        config.Slot0.kV = 0.120;
        config.Slot0.kA = 0.0;

        config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        config.MotionMagic.MotionMagicCruiseVelocity = 50;
        config.MotionMagic.MotionMagicAcceleration = 100;
        config.MotionMagic.MotionMagicJerk = 1000;
        motor.clearStickyFaults();
        motor.getConfigurator().apply(config);
        PhoenixUtil.run(() -> motor.clearStickyFaults());
        PhoenixUtil.run(() -> motor.getConfigurator().apply(config));
    }

    public Command distanceBalance(DoubleSupplier distance) {
        return commandBuilder("Intake.runState()")
                .onExecute(() -> {
                    var maxVelocity = new MotionMagicVoltage(distance.getAsDouble());

                    motor.setControl(maxVelocity);

                })
                .onEnd(() -> {
                    motor.stopMotor();
                });
    }
}
