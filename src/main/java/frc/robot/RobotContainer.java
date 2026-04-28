//backup file
package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.BallCollect;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.VisionSubsystem;
import frc.robot.subsystems.IntakeSystems;
import frc.robot.subsystems.LiftArm;
import frc.robot.subsystems.Shooter;

public class RobotContainer {

    ///////////////////
    /// SubSystem   ///
    ///////////////////
    
    Shooter shooters;
    LiftArm liftArm;
    BallCollect ballCollect;
    // IntakeSystems intakeSystem; // / ! \

    ///////////////////
    /// CONSTANTS   ///
    ///////////////////

    //2.75 and this should be adjusted with PathPlanner
    //2.5 is our safe max
    private static double FAST_MAX_SPEED = 2.6;
    private static final double SLOW_MAX_SPEED = FAST_MAX_SPEED / 5.0;

    // Expo drive: joystick magnitude below this threshold uses EXPO_INNER_SPEED,
    // above it uses FAST_MAX_SPEED. Separate from slow mode.
    private static final double EXPO_THRESHOLD   = 0.5;
    private static final double EXPO_INNER_SPEED = FAST_MAX_SPEED / 1.5;

    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    // Heading tolerance for snap-to-angle modes (degrees)
    private static final double SNAP_TOLERANCE_DEG = 2.0;

    //////////////////////
    /// SWERVE REQUEST ///
    //////////////////////

    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
        .withDeadband(FAST_MAX_SPEED * 0.1)
        .withRotationalDeadband(MaxAngularRate * 0.1)
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final SwerveRequest.FieldCentricFacingAngle driveAtHub =
        new SwerveRequest.FieldCentricFacingAngle()
            .withDeadband(FAST_MAX_SPEED * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
            .withMaxAbsRotationalRate(RotationsPerSecond.of(.4).in(RadiansPerSecond));

    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point    = new SwerveRequest.PointWheelsAt();

    ////////////////
    /// CONTROLS ///
    ////////////////

    private final CommandXboxController joystick         = new CommandXboxController(0);
    private final CommandXboxController operatorJoystick = new CommandXboxController(1);

    private final Telemetry logger = new Telemetry(FAST_MAX_SPEED);

    public final CommandSwerveDrivetrain drivetrain;
    public final VisionSubsystem vision;

    ////////////////////
    /// DRIVE MODES  ///
    ////////////////////

    private boolean m_autoRotateEnabled   = false;
    private boolean m_slowModeEnabled     = false;
    private boolean m_feedModeEnabled     = false;
    private boolean m_turboModeEnabled    = false;

    private boolean m_snapToHub           = false;
    private boolean m_snapToAllianceWall  = false;
    private boolean m_snapToRight         = false;
    private boolean m_snapToLeft          = false;

    private boolean deckOn = false;
    private boolean shooterOn = false;
    IntakeSystems deck;

    private boolean m_fullFieldFerry = false;

    /////////////////////
    /// AUTO CHOOSER  ///
    /////////////////////

    private final SendableChooser<Command> autoChooser;

    public RobotContainer() {
        drivetrain = TunerConstants.createDrivetrain();
        vision = new VisionSubsystem(drivetrain);

        driveAtHub.HeadingController.setPID(10.0, 0.0, 0.1);

        shooters = new Shooter();
        ballCollect = new BallCollect();
        liftArm = new LiftArm();
        deck = new IntakeSystems();

        // intakeSystem = new IntakeSystems();

        NamedCommands.registerCommand("Run deck",
            Commands.runOnce(() -> deck.intakeOnOrOff(true, shooters.areShootersReady())));

        NamedCommands.registerCommand("Turn off deck",
            Commands.runOnce(() -> deck.intakeOnOrOff(false, shooters.areShootersReady())));

        NamedCommands.registerCommand("Shooters on",
            Commands.runOnce(() -> shooters.shooterOnOrOff(true)));

        NamedCommands.registerCommand("Shooters off",
            Commands.runOnce(() -> shooters.shooterOnOrOff(false)));

        NamedCommands.registerCommand("Auto Align to hub",
            drivetrain.applyRequest(() -> {
                boolean isRed = vision.isRedAlliance();
                double hubAngle = vision.getAngleToHub();
                return driveAtHub
                    .withVelocityX(0)
                    .withVelocityY(0)
                    .withTargetDirection(Rotation2d.fromDegrees(isRed ? hubAngle - 180 : hubAngle));
            })
            .until(() -> Math.abs(vision.getRotationErrorToHub()) <= SNAP_TOLERANCE_DEG)
            .withTimeout(2.0)
        );

        NamedCommands.registerCommand("Stop Align to hub",
            Commands.runOnce(() -> m_autoRotateEnabled = false));

        NamedCommands.registerCommand("Turn on or off lift arm",
            Commands.runOnce(() -> liftArm.moveAllTheWay()));

        NamedCommands.registerCommand("On Jiggle Lift arm",
            Commands.run(() -> liftArm.jiggle(true))
                .withTimeout(1.0));  // however long you need it to jiggle

        NamedCommands.registerCommand("Off Jiggle Lift arm",
            Commands.run(() -> liftArm.jiggle(false))
                .withTimeout(1.0));  // however long you need it to jiggle

        // Auto uses collectAuto() for the rollers, not collectOn();
        NamedCommands.registerCommand("Ball Collect toggle",
            Commands.runOnce(() -> ballCollect.collectAuto()));

        configureBindings();

        // AutoBuilder is already configured inside CommandSwerveDrivetrain constructor,
        // so we can build the chooser here safely.
        autoChooser = AutoBuilder.buildAutoChooser();
        SmartDashboard.putData("Auto Chooser", autoChooser);
    }

    private void configureBindings() {

        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() -> {

                boolean isRed = vision.isRedAlliance();

                if (m_autoRotateEnabled) {
                    double hubAngle = vision.getAngleToHub();
                    
                    // make sure when deck is run, that the shooters are ready before we run deck
                    if (deckOn) {
                        deck.intakeOnOrOff(true, shooters.areShootersReady());
                    } else {
                        deck.intakeOnOrOff(false, shooters.areShootersReady());
                    }
                    return driveAtHub
                        .withVelocityX(0)
                        .withVelocityY(-joystick.getLeftX() / 5 * FAST_MAX_SPEED)
                        .withTargetDirection(Rotation2d.fromDegrees(isRed ? hubAngle - 180 : hubAngle));

                } else if (m_fullFieldFerry) {
                    // override rps to something high and shoot

                    // make sure the shooters know to override calculated rps
                    // TEST THIS
                    shooters.fullFieldFerry = true;

                    ///////// left off here

                    
                } else if (m_feedModeEnabled) {
                    double feedAngle = isRed ? 0.0 : 180;
                    if (deckOn) {
                        deck.intakeOnOrOff(true, shooters.areShootersReady());
                    } else {
                        deck.intakeOnOrOff(false, shooters.areShootersReady());
                    }
                    return driveAtHub
                        .withVelocityX(-joystick.getLeftY() * FAST_MAX_SPEED)
                        .withVelocityY(-joystick.getLeftX() * FAST_MAX_SPEED)
                        .withTargetDirection(Rotation2d.fromDegrees(feedAngle));

                } else if (m_snapToHub) {
                    double target = isRed ? 0.0 : 180.0;
                    double err = vision.getThetaDegrees() - target;
                    while (err >  180.0) err -= 360.0;
                    while (err < -180.0) err += 360.0;
                    if (Math.abs(err) <= SNAP_TOLERANCE_DEG) m_snapToHub = false;
                    if (deckOn) {
                        deck.intakeOnOrOff(true, shooters.areShootersReady());
                    } else {
                        deck.intakeOnOrOff(false, shooters.areShootersReady());
                    }
                    return driveAtHub
                        .withVelocityX(-joystick.getLeftY() * FAST_MAX_SPEED)
                        .withVelocityY(-joystick.getLeftX() * FAST_MAX_SPEED)
                        .withTargetDirection(Rotation2d.fromDegrees(target));

                } else if (m_snapToAllianceWall) {
                    double target = isRed ? 180.0 : 0.0;
                    double err = vision.getThetaDegrees() - target;
                    while (err >  180.0) err -= 360.0;
                    while (err < -180.0) err += 360.0;
                    if (Math.abs(err) <= SNAP_TOLERANCE_DEG) m_snapToAllianceWall = false;
                    if (deckOn) {
                        deck.intakeOnOrOff(true, shooters.areShootersReady());
                    } else {
                        deck.intakeOnOrOff(false, shooters.areShootersReady());
                    }
                    return driveAtHub
                        .withVelocityX(-joystick.getLeftY() * FAST_MAX_SPEED)
                        .withVelocityY(-joystick.getLeftX() * FAST_MAX_SPEED)
                        .withTargetDirection(Rotation2d.fromDegrees(target));

                } else if (m_snapToRight) {
                    double target = isRed ? -90.0 : 90.0;
                    double err = vision.getThetaDegrees() - target;
                    while (err >  180.0) err -= 360.0;
                    while (err < -180.0) err += 360.0;
                    if (Math.abs(err) <= SNAP_TOLERANCE_DEG) m_snapToRight = false;
                    if (deckOn && shooters.areShootersReady()) {
                        deck.intakeOnOrOff(true, shooters.areShootersReady());
                    } else {
                        deck.intakeOnOrOff(false, shooters.areShootersReady());
                    }
                    return driveAtHub
                        .withVelocityX(-joystick.getLeftY() * FAST_MAX_SPEED)
                        .withVelocityY(-joystick.getLeftX() * FAST_MAX_SPEED)
                        .withTargetDirection(Rotation2d.fromDegrees(target));

                } else if (m_snapToLeft) {
                    double target = isRed ? 90.0 : -90.0;
                    double err = vision.getThetaDegrees() - target;
                    while (err >  180.0) err -= 360.0;
                    while (err < -180.0) err += 360.0;
                    if (Math.abs(err) <= SNAP_TOLERANCE_DEG) m_snapToLeft = false;
                    if (deckOn) {
                        deck.intakeOnOrOff(true, shooters.areShootersReady());
                    } else {
                        deck.intakeOnOrOff(false, shooters.areShootersReady());
                    }
                    return driveAtHub
                        .withVelocityX(-joystick.getLeftY() * FAST_MAX_SPEED)
                        .withVelocityY(-joystick.getLeftX() * FAST_MAX_SPEED)
                        .withTargetDirection(Rotation2d.fromDegrees(target));

                } else if (m_slowModeEnabled) {
                    if (deckOn == true) {
                        deck.intakeOnOrOff(true, shooters.areShootersReady());
                        shooters.shooterOnOrOff(true);
                    } else if (deckOn == false && shooterOn == true) {
                        deck.intakeOnOrOff(false, shooters.areShootersReady());
                        shooters.shooterOnOrOff(true);
                    } else {
                        deck.intakeOnOrOff(false, shooters.areShootersReady());
                        shooters.shooterOnOrOff(false);
                    }
                    return drive
                        .withVelocityX(-joystick.getLeftY() / 5 * FAST_MAX_SPEED)
                        .withVelocityY(-joystick.getLeftX() / 5 * FAST_MAX_SPEED)
                        .withRotationalRate(-joystick.getRightX() / 5 * MaxAngularRate);
                } /*else if (m_turboModeEnabled) {
                    FAST_MAX_SPEED = 4.0;

                    return drive
                        .withVelocityX(-joystick.getLeftY() * FAST_MAX_SPEED)
                        .withVelocityY(-joystick.getLeftX() * FAST_MAX_SPEED)
                        .withRotationalRate(-joystick.getRightX() * MaxAngularRate);
                } */
                else {
                    // Expo drive: gentle input = slow, pushed past threshold = full speed
                    if (deckOn == true) {
                        deck.intakeOnOrOff(true, shooters.areShootersReady());
                        shooters.shooterOnOrOff(true);
                    } else if (deckOn == false && shooterOn == true) {
                        deck.intakeOnOrOff(false, shooters.areShootersReady());
                        shooters.shooterOnOrOff(true);
                    } else {
                        deck.intakeOnOrOff(false, shooters.areShootersReady());
                        shooters.shooterOnOrOff(false);
                    }

                    double rawX   = -joystick.getLeftY();
                    double rawY   = -joystick.getLeftX();
                    double rawRot = -joystick.getRightX();
                    double magnitude = Math.hypot(rawX, rawY);
                    double expoSpeed = (magnitude < EXPO_THRESHOLD)
                        ? EXPO_INNER_SPEED
                        : FAST_MAX_SPEED; // this seems to set the max speed based on joystick pos
                    double expoRot = (Math.abs(rawRot) < EXPO_THRESHOLD)
                        ? MaxAngularRate * (EXPO_INNER_SPEED / FAST_MAX_SPEED)
                        : MaxAngularRate;
                    return drive
                        .withVelocityX(rawX * expoSpeed)
                        .withVelocityY(rawY * expoSpeed)
                        .withRotationalRate(rawRot * expoRot);
                    
                }
            })
        );
        
        joystick.leftBumper().whileTrue(Commands.runOnce(() -> m_slowModeEnabled = true));
        joystick.leftBumper().whileFalse(Commands.runOnce(() -> m_slowModeEnabled = false));

        joystick.rightBumper().whileTrue(Commands.runOnce(() -> m_autoRotateEnabled = true));
        joystick.rightBumper().whileFalse(Commands.runOnce(() -> m_autoRotateEnabled = false));
        
        
        joystick.rightTrigger().whileTrue(Commands.runOnce(() -> FAST_MAX_SPEED = 4.0));
        joystick.rightTrigger().whileFalse(Commands.runOnce(() -> FAST_MAX_SPEED = 2.6));
        

        /* 
        operatorJoystick.a().onTrue(Commands.runOnce(() -> m_feedModeEnabled = !m_feedModeEnabled));
        */
        
        joystick.povUp().onTrue(Commands.runOnce(() -> m_snapToHub = true));
        joystick.povUp().onFalse(Commands.runOnce(() -> m_snapToHub = false));

        joystick.povDown().onTrue(Commands.runOnce(() -> m_snapToAllianceWall = true));
        joystick.povDown().onFalse(Commands.runOnce(() -> m_snapToAllianceWall = false));

        joystick.povRight().onTrue(Commands.runOnce(() -> m_snapToRight = true));
        joystick.povRight().onFalse(Commands.runOnce(() -> m_snapToRight = false));

        joystick.povLeft().onTrue(Commands.runOnce(() -> m_snapToLeft = true));
        joystick.povLeft().onFalse(Commands.runOnce(() -> m_snapToLeft = false));


        // this is the shoot button
        // eventually this will be auto align and the entire routine for that as well
        operatorJoystick.rightBumper()
            .whileTrue(Commands.runOnce(() -> deckOn = true))
            .onFalse(Commands.runOnce(() -> deckOn = false));

            /*
             shooters.shooterOnOrOff(true);
            //armShakeOn = true;
            //System.out.println("shooting"); 
             
             */

        operatorJoystick.leftBumper()
            .whileTrue(Commands.runOnce(() -> shooterOn = true));
            // .onFalse(Commands.runOnce(() -> shooterOn = false));

        // change this to whatever button alpha wants this to be on
        operatorJoystick.a()
            .whileTrue(Commands.runOnce(() -> m_fullFieldFerry = true))
            .onFalse(Commands.runOnce(() -> m_fullFieldFerry = false));

        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        /* 
        joystick.back().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.back().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.start().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.start().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        */
        drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
        //return new PathPlannerAuto("New Auto");
    }

    public Pose2d getPose()  { return vision.getEstimatedPose(); }
    public double getX()     { return vision.getX(); }
    public double getY()     { return vision.getY(); }
    public double getTheta() { return vision.getThetaDegrees(); }
    public boolean isFeedModeEnabled() { return m_feedModeEnabled; }

    public Shooter getShooter() {
        return shooters;
    }

    public LiftArm getLiftArm() {
        return liftArm;
    }

    public IntakeSystems getDeck() {
        return deck;
    }

    public BallCollect getBallCollect() {
        return ballCollect;
    }

    public VisionSubsystem getVisionSubsystem() {
        return vision;
    }
}