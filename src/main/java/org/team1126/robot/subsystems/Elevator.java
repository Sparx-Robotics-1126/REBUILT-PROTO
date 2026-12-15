package org.team1126.robot.subsystems;

//MAXPlanetary 5:1 + 4:1
import static org.team1126.robot.Constants.ELEVATOR_MOTOR_LEAD;
import static org.team1126.robot.Constants.ELEVATOR_MOTOR_FOLLOW;


import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.*;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.epilogue.NotLogged;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Commands;
import org.team1126.lib.tunable.TunableTable;
import org.team1126.lib.tunable.Tunables;
import org.team1126.lib.util.command.GRRSubsystem;


@Logged
public final class Elevator extends GRRSubsystem {

    /** Name used for this subsystem in the system check (SystemStatus/Elevator on the dashboard). */
    public static final String SYSTEM_CHECK_NAME = "Elevator";

    // ------------------------------------------------------------------
    // Mechanism geometry
    // ------------------------------------------------------------------

    /** Two stacked MAXPlanetary cartridges: 5:1 x 4:1. */
    private static final double GEAR_RATIO = 5.0 * 4.0;

    /**
     * Chain travel per sprocket revolution. For roller chain this is exact:
     * teeth x pitch, no pitch-diameter approximation needed.
     * 22T on #25 chain (0.250" pitch) = 5.500 inches per sprocket revolution.
     */
    private static final double SPROCKET_TEETH = 22.0;
    private static final double CHAIN_PITCH_IN = 0.250;
    private static final double INCHES_PER_SPROCKET_ROT = SPROCKET_TEETH * CHAIN_PITCH_IN;

    /**
     * Carriage travel per motor revolution: 5.5 in / 20 = 0.275 in.
     * Feeding this to the encoder's conversion factors puts every position in
     * inches of carriage travel and every velocity in inches per second.
     */
    private static final double INCHES_PER_MOTOR_ROT = INCHES_PER_SPROCKET_ROT / GEAR_RATIO;

    /**
     * Elevator travel, in inches of carriage movement. Up is positive, 0 is on
     * the bottom hard stop.
     *
     * <p>TODO: ELEVATOR_TOP_IN is a placeholder - set it to the real usable travel.
     */
    private static final double ELEVATOR_BOTTOM_IN = 0.0;
    private static final double ELEVATOR_TOP_IN = 24.0;

    // ------------------------------------------------------------------
    // Control gains
    // ------------------------------------------------------------------

    /**
     * Volts needed to hold the carriage against gravity. kG is the LINEAR
     * gravity term - constant at every height - which is why this subsystem
     * uses it instead of the kCos term an arm would use. REVLib silently
     * ignores kG if kCos has ever been set on the same slot, so kCos must stay
     * out of this config entirely.
     *
     * <p>Measure it: feed the lead motor volts until the carriage holds station.
     */
    private static final double ELEVATOR_kG = 0.35;

    /** Slot 0 travels up, slot 1 travels down. Gravity makes the two directions behave differently. */
    private static final double UP_kP = 0.1;
    private static final double DOWN_kP = 0.08;

    /**
     * MAXMotion limits, in the encoder's converted units: inches per second and
     * inches per second squared. A NEO's 5676 RPM free speed through 20:1 on a
     * 22T sprocket is about 26 in/s, so these sit near half of theoretical.
     */
    private static final double UP_CRUISE_IN_S = 12.0;
    private static final double UP_ACCEL_IN_S2 = 48.0;
    private static final double DOWN_CRUISE_IN_S = 10.0;
    private static final double DOWN_ACCEL_IN_S2 = 36.0;
    private static final double ALLOWED_PROFILE_ERROR_IN = 0.25;

    /**
     * Stator current limit, amps. At 20:1 two NEOs can put far more torque into
     * the MAXPlanetary stack than it is rated to carry, so this limit - not the
     * gearbox - is what keeps a jammed carriage from stripping a stage.
     */
    private static final int CURRENT_LIMIT_AMPS = 40;

    private final SparkMax elevatorMotorLead;
    private final SparkMax elevatorMotorFollow;

    private static final TunableTable tunables = Tunables.getNested("elevator");

    private SparkMaxConfig elevatorConfig;
    private SparkClosedLoopController elevatorController;
    private final Tunables.TunableDouble testHeight = tunables.value("Test Height (in)", 12.0);

    /**
     * How far one button press moves the carriage, in inches. Deliberately
     * small for bring-up - raise it from the dashboard once the travel,
     * direction and gains are confirmed.
     */
    private final Tunables.TunableDouble jogIncrement = tunables.value("Jog Increment (in)", 1.0);

    public Elevator() {
        elevatorMotorLead = new SparkMax(ELEVATOR_MOTOR_LEAD, SparkLowLevel.MotorType.kBrushless);
        elevatorMotorFollow = new SparkMax(ELEVATOR_MOTOR_FOLLOW, SparkLowLevel.MotorType.kBrushless);
        elevatorConfig = new SparkMaxConfig();
        elevatorController = elevatorMotorLead.getClosedLoopController();

        elevatorConfig.idleMode(SparkBaseConfig.IdleMode.kBrake).smartCurrentLimit(CURRENT_LIMIT_AMPS);

        // Report position in inches of carriage travel and velocity in inches per second.
        elevatorConfig.encoder
            .positionConversionFactor(INCHES_PER_MOTOR_ROT)
            .velocityConversionFactor(INCHES_PER_MOTOR_ROT / 60.0);

        // Backstop for a runaway setpoint. These ride on the lead's encoder, so
        // they are only as good as its zero - see home()/zeroHere().
        elevatorConfig.softLimit
            .reverseSoftLimit(ELEVATOR_BOTTOM_IN)
            .reverseSoftLimitEnabled(true)
            .forwardSoftLimit(ELEVATOR_TOP_IN)
            .forwardSoftLimitEnabled(true);

        // Going up (slot 0)
        elevatorConfig.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .p(UP_kP, ClosedLoopSlot.kSlot0)
            .i(0, ClosedLoopSlot.kSlot0)
            .d(0, ClosedLoopSlot.kSlot0)
            .feedForward.kG(ELEVATOR_kG, ClosedLoopSlot.kSlot0);
        elevatorConfig.closedLoop.maxMotion
            .cruiseVelocity(UP_CRUISE_IN_S, ClosedLoopSlot.kSlot0)
            .maxAcceleration(UP_ACCEL_IN_S2, ClosedLoopSlot.kSlot0)
            .allowedProfileError(ALLOWED_PROFILE_ERROR_IN, ClosedLoopSlot.kSlot0);

        // Coming down (slot 1) - gravity is helping, so ease off.
        elevatorConfig.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .p(DOWN_kP, ClosedLoopSlot.kSlot1)
            .i(0, ClosedLoopSlot.kSlot1)
            .d(0, ClosedLoopSlot.kSlot1)
            .feedForward.kG(ELEVATOR_kG, ClosedLoopSlot.kSlot1);
        elevatorConfig.closedLoop.maxMotion
            .cruiseVelocity(DOWN_CRUISE_IN_S, ClosedLoopSlot.kSlot1)
            .maxAcceleration(DOWN_ACCEL_IN_S2, ClosedLoopSlot.kSlot1)
            .allowedProfileError(ALLOWED_PROFILE_ERROR_IN, ClosedLoopSlot.kSlot1);

        // A bottom limit switch would give the carriage a real zero at boot. Wire
        // one to the lead's data port and enable it here, then zeroHere() on trigger.
        // elevatorConfig.limitSwitch
        //     .reverseLimitSwitchEnabled(true)
        //     .reverseLimitSwitchType(LimitSwitchConfig.Type.kNormallyOpen);

        elevatorMotorLead.configure(elevatorConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

        // The follower needs brake mode and a current limit of its own:
        // kResetSafeParameters wipes everything not set here, and the default
        // idle mode is Coast - which would leave half the elevator free to
        // back-drive whenever the robot is disabled.
        SparkMaxConfig followConfig = new SparkMaxConfig();
        followConfig
            .idleMode(SparkBaseConfig.IdleMode.kBrake)
            .smartCurrentLimit(CURRENT_LIMIT_AMPS)
            .follow(ELEVATOR_MOTOR_LEAD, true);
        elevatorMotorFollow.configure(followConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

        tunables.add("Elevator Motor Lead", elevatorMotorLead);
        tunables.add("Elevator Motor Follower", elevatorMotorFollow);

        // System check: watch these devices for faults and register the system check
        // FaultReporter.getInstance().registerHardware(SYSTEM_CHECK_NAME, "elevator lead", elevatorMotorLead);
        // FaultReporter.getInstance().registerHardware(SYSTEM_CHECK_NAME, "elevator follower", elevatorMotorFollow);
        // FaultReporter.getInstance().registerSystemCheck(SYSTEM_CHECK_NAME, this::systemCheck);
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Elevator Height (in)", getHeight());
        SmartDashboard.putNumber("Elevator Velocity (in/s)", elevatorMotorLead.getEncoder().getVelocity());
        SmartDashboard.putNumber("Elevator Motor Output Current", elevatorMotorLead.getOutputCurrent());
        SmartDashboard.putNumber("Elevator Motor Applied Output", elevatorMotorLead.getAppliedOutput());
        SmartDashboard.putNumber("Elevator Motor Bus Voltage", Math.abs(elevatorMotorLead.getBusVoltage()));
        SmartDashboard.putNumber("Elevator Motor Temperature", elevatorMotorLead.getMotorTemperature());
    }

    /** Carriage height above the bottom stop, in inches. */
    @NotLogged
    public double getHeight() {
        return elevatorMotorLead.getEncoder().getPosition();
    }

    /** Calls the carriage's current spot the bottom of the travel. */
    @NotLogged
    public void zeroHere() {
        elevatorMotorLead.getEncoder().setPosition(ELEVATOR_BOTTOM_IN);
    }

    /** Drives to a height using the upward gains. Height is clamped to the travel. */
    @NotLogged
    public void moveUpTo(double heightInches) {
        this.elevatorController.setSetpoint(
            MathUtil.clamp(heightInches, ELEVATOR_BOTTOM_IN, ELEVATOR_TOP_IN),
            SparkBase.ControlType.kMAXMotionPositionControl,
            ClosedLoopSlot.kSlot0
        );
    }

    /** Drives to a height using the downward gains. Height is clamped to the travel. */
    @NotLogged
    public void moveDownTo(double heightInches) {
        this.elevatorController.setSetpoint(
            MathUtil.clamp(heightInches, ELEVATOR_BOTTOM_IN, ELEVATOR_TOP_IN),
            SparkBase.ControlType.kMAXMotionPositionControl,
            ClosedLoopSlot.kSlot1
        );
    }

    /** Holds the carriage at a height, picking the gain slot from the direction of travel. */
    @NotLogged
    public Command goToHeight(double heightInches) {
        return commandBuilder()
            .onExecute(() -> {
                if (heightInches >= getHeight()) {
                    moveUpTo(heightInches);
                } else {
                    moveDownTo(heightInches);
                }
            })
            .withName("Elevator.goToHeight(" + heightInches + ")");
    }

    /**
     * Sends the carriage to the bottom of its travel and holds it there.
     *
     * <p>One-shot: it sets the setpoint and ends. The Spark keeps driving to
     * that setpoint on its own, so the carriage still arrives and holds - and
     * the button is free again immediately for another press.
     */
    @NotLogged
    public Command home() {
        return commandBuilder("Elevator.home()").onInitialize(() -> moveDownTo(ELEVATOR_BOTTOM_IN)).isFinished(true);
    }

    /**
     * Steps the carriage up by one jog increment, then holds.
     *
     * <p>Each press is measured from where the carriage actually is, not from
     * the last setpoint. Presses while it is still travelling therefore give a
     * shorter step rather than stacking up, and a stalled carriage can't be
     * walked past its own position - both of which are what you want on a test
     * platform.
     */
    @NotLogged
    public Command jogUp() {
        return commandBuilder("Elevator.jogUp()")
            .onInitialize(() -> moveUpTo(getHeight() + jogIncrement.get()))
            .isFinished(true);
    }

    /** Steps the carriage down by one jog increment, then holds. See {@link #jogUp()}. */
    @NotLogged
    public Command jogDown() {
        return commandBuilder("Elevator.jogDown()")
            .onInitialize(() -> moveDownTo(getHeight() - jogIncrement.get()))
            .isFinished(true);
    }

    /**
     * Calls the carriage's current spot the bottom of the travel, re-seating the
     * soft limits around it. Bind this with {@code ignoringDisable(true)} so the
     * carriage can be pushed to the bottom stop by hand while the robot is
     * disabled and zeroed there.
     */
    @NotLogged
    public Command zeroHeightHere() {
        return commandBuilder("Elevator.zeroHeightHere()").onInitialize(this::zeroHere).isFinished(true);
    }

    @NotLogged
    public Command stopElevator() {
        return commandBuilder().onExecute(() -> elevatorMotorLead.setVoltage(0));
    }

    // ------------------------------------------------------------------
    // System check (see lib/systemcheck/README.md)
    // ------------------------------------------------------------------

    /** If the carriage ever reads this far outside its travel, the check stops it. Inches. */
    private static final double CHECK_ELEVATOR_RANGE_MARGIN = 0.5;
    /** How close the carriage must get to its target, in inches. */
    // private static final double CHECK_ELEVATOR_TOLERANCE = 0.5;
    /** How long each move gets to reach its target, in seconds. */
    // private static final double CHECK_ELEVATOR_TIMEOUT = 4.0;
    /** Only compare the two elevator motors if the leader drew at least this much current, in amps. */
    // private static final double CHECK_ELEVATOR_MIN_CURRENT = 5.0;
    /** The follower must draw at least this fraction of the leader's peak current. */
    // private static final double CHECK_FOLLOWER_CURRENT_RATIO = 0.5;

    /**
     * Elevator system check:
     * <ol>
     *   <li>Lowers, raises, then lowers the carriage using the same controller
     *       settings as {@link #home()} / {@link #goToHeight(double)}, and
     *       checks each move reaches its height in time.</li>
     *   <li>During each move, compares the peak current of the two elevator
     *       motors. If the follower isn't drawing current while the leader is,
     *       the follower isn't helping (unplugged motor wires, bad follower
     *       config), even if the leader alone can still move the carriage.</li>
     * </ol>
     * The carriage only ever targets heights between 0 (bottom) and the top of
     * its travel, even if the "Test Height (in)" tunable is set outside that
     * range. If it ever reads outside that range (for example the robot was
     * powered on with the carriage off the bottom stop, so the encoder's 0 is
     * wrong), the check stops the elevator and reports it.
     *
     * <p><b>The elevator needs room to travel its full height.</b>
     */
    // public Command systemCheck() {
    //     double raised = MathUtil.clamp(testHeight.get(), ELEVATOR_BOTTOM_IN, ELEVATOR_TOP_IN);
    //     return Commands.sequence(
    //         checkElevatorMove("down", ELEVATOR_BOTTOM_IN, false),
    //         checkElevatorMove("up", raised, true),
    //         checkElevatorMove("down", ELEVATOR_BOTTOM_IN, false)
    //     )
    //         .until(this::elevatorOutOfRange)
    //         .finallyDo(() -> {
    //             if (elevatorOutOfRange()) {
    //                 elevatorMotorLead.setVoltage(0.0);
    //                 FaultReporter.getInstance()
    //                     .addFault(
    //                         SYSTEM_CHECK_NAME,
    //                         String.format(
    //                             "[elevator] read %.2f in, outside its 0 to %.2f travel - check stopped. Was the carriage on the bottom stop when the robot was powered on?",
    //                             getHeight(),
    //                             ELEVATOR_TOP_IN
    //                         )
    //                     );
    //             }
    //         })
    //         .withName("Elevator.systemCheck()");
    // }

    private boolean elevatorOutOfRange() {
        double height = getHeight();
        return height < ELEVATOR_BOTTOM_IN - CHECK_ELEVATOR_RANGE_MARGIN
            || height > ELEVATOR_TOP_IN + CHECK_ELEVATOR_RANGE_MARGIN;
    }

    /**
     * Moves the carriage to a height with the same controller settings the match
     * commands use (slot 0 going up, slot 1 coming down), checks it gets there,
     * and compares the two elevator motors' current while it moves.
     */
    // private Command checkElevatorMove(String label, double target, boolean raising) {
    //     Command moveCommand = commandBuilder("Elevator.systemCheck(" + label + ")").onExecute(() -> {
    //         if (raising) {
    //             moveUpTo(target);
    //         } else {
    //             moveDownTo(target);
    //         }
    //     });

    //     double[] peakCurrent = { 0.0, 0.0 }; // leader, follower

    //     Command reset = Commands.runOnce(() -> {
    //         peakCurrent[0] = 0.0;
    //         peakCurrent[1] = 0.0;
    //     });

    //     // Runs alongside the move (no requirements) and records the highest current each motor draws.
    //     Command sampleCurrent = Commands.run(() -> {
    //         peakCurrent[0] = Math.max(peakCurrent[0], Math.abs(elevatorMotorLead.getOutputCurrent()));
    //         peakCurrent[1] = Math.max(peakCurrent[1], Math.abs(elevatorMotorFollow.getOutputCurrent()));
    //     });

    //     Command move = SystemChecks.moveToPosition(
    //         SYSTEM_CHECK_NAME,
    //         "elevator " + label,
    //         moveCommand,
    //         this::getHeight,
    //         target,
    //         CHECK_ELEVATOR_TOLERANCE,
    //         CHECK_ELEVATOR_TIMEOUT,
    //         "in"
    //     );

    //     Command compareCurrent = Commands.runOnce(() -> {
    //         double lead = peakCurrent[0];
    //         double follow = peakCurrent[1];
    //         if (lead >= CHECK_ELEVATOR_MIN_CURRENT && follow < CHECK_FOLLOWER_CURRENT_RATIO * lead) {
    //             FaultReporter.getInstance()
    //                 .addFault(
    //                     SYSTEM_CHECK_NAME,
    //                     String.format(
    //                         "[elevator follower] drew only %.1f A while the leader drew %.1f A (%s) - check follower motor wires and follow config",
    //                         follow,
    //                         lead,
    //                         label
    //                     )
    //                 );
    //         }
    //     });

    //     return Commands.sequence(reset, Commands.deadline(move, sampleCurrent), compareCurrent);
    // }
}
