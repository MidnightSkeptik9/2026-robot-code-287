// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.SignalLogger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import frc.robot.subsystems.BallCollect;
import frc.robot.subsystems.IntakeSystems;
import frc.robot.subsystems.LiftArm;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.VisionSubsystem;
import frc.robot.LimelightHelpers;

public class Robot extends TimedRobot {
    private Command m_autonomousCommand;

    /*
    NetworkTable table = NetworkTableInstance.getDefault().getTable("limelight");
 */
    private final RobotContainer m_robotContainer;

    //Subsystems init
    private Shooter shooters;
    private IntakeSystems deck;
    private BallCollect ballCollect;
    private LiftArm liftArm;
    private VisionSubsystem vision;

    private boolean armShakeOn;
    private boolean jiggleOn = false;

    XboxController controllerDoug = new XboxController(0);
    XboxController controllerAlpha = new XboxController(1);

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    public Robot() {
        m_robotContainer = new RobotContainer();
        
        shooters = m_robotContainer.getShooter();
        ballCollect = m_robotContainer.getBallCollect();
        liftArm = m_robotContainer.getLiftArm();
        deck = m_robotContainer.getDeck();

        vision = m_robotContainer.getVisionSubsystem();

        armShakeOn = false;

        liftArm.zero();
        SignalLogger.enableAutoLogging(false);
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        CommandScheduler.getInstance().run(); 
        //SignalLogger.enableAutoLogging(false);
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        ballCollect.setAutoOn(true);
        m_autonomousCommand = m_robotContainer.getAutonomousCommand();

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }

        // set the drivetrain auto configs (current limits)
        m_robotContainer.drivetrain.applyAutoConfigs();
        
        // set the ball roller auto configs (current limits)
        m_robotContainer.ballCollect.applyBallCollectAutoConfigs();

        // set the intake system auto configs
        m_robotContainer.deck.applyIntakeSystemsAutoConfigs();

        // set the lift arm auto configs
        m_robotContainer.liftArm.applyLiftArmAutoConfigs();

        // set the shooter teleop configs
        m_robotContainer.shooters.applyShooterAutoConfigs();

        
    }

    @Override
    public void autonomousPeriodic() {
        //System.out.println("Robot Pose: " + m_robotContainer.getPose());

        shooters.setRPS(m_robotContainer.isFeedModeEnabled()
            ? m_robotContainer.vision.getFeedRPS()
            : vision.getShooterRPS());

        /* 
            if (deck.isIntakeOn()) {
            liftArm.shakeArm();
        }
        */
    }

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }

        ballCollect.setAutoOn(false);

        // set the drivetrain teleop configs (current limits)
        m_robotContainer.drivetrain.applyTeleopConfigs();

        // set the ball roller teleop configs (current limits)
        m_robotContainer.ballCollect.applyBallCollectTeleopConfigs();

        // set the intake system teleop configs
        m_robotContainer.deck.applyIntakeSystemsTeleopConfigs();

        // set the lift arm teleop configs
        m_robotContainer.liftArm.applyLiftArmTeleConfigs();

        // set the shooter teleop configs
        m_robotContainer.shooters.applyShooterTeleConfigs();

        //vision.resetPose(new Pose2d());
    }

    @Override
    public void teleopPeriodic() {
        //constantly called functions
        //System.out.println("Robot Pose: " + m_robotContainer.getPose());

        shooters.setRPS(m_robotContainer.isFeedModeEnabled()
            ? m_robotContainer.vision.getFeedRPS()
            : vision.getShooterRPS());

        ///////////////////////////
        /// DRIVER CONTROLLER  ///
        /////////////////////////

        if(controllerDoug.getLeftTriggerAxis() >= .25) {
            ballCollect.collectOn();
        } else if(controllerDoug.getLeftTriggerAxis() < .25) {
            ballCollect.collectOff();
        }

        /*if (controllerDoug.getXButtonPressed()) {
            //intake
            ballCollect.collectOnOrOff();

            //shooters.decreaseRPS();
            //System.out.println("Yasin made this line of code happen");
        }
        */

        if (controllerDoug.getYButtonPressed() && !deck.isIntakeOn()) {
            //shooters.increaseRPS();
            liftArm.moveAllTheWay();
            //System.out.println("moving lift fully");
        }

        else if (controllerDoug.getBButtonPressed()) {
            //jiggleOn = true;
            liftArm.jiggle(true);
        }

        else if (controllerDoug.getBButtonReleased()) {
            liftArm.jiggle(false);
        }

        /* 
        if (deck.isIntakeOn() && jiggleOn == false) {
            liftArm.shakeArm();
        }
        */

        ////////////////////////////
        /// Operator CONTROLLER ///
        //////////////////////////

        /*if (controllerAlpha.getRightTriggerAxis() >= .25) {
            shooters.shooterOnOrOff(true);
            //armShakeOn = true;
            //System.out.println("shooting");
        }
        
        else if (controllerAlpha.getRightTriggerAxis() < .25) {
            shooters.shooterOnOrOff(false);
            //armShakeOn = false;
            //System.out.println("not shooting");
        }

        */
        
        /* 
        if (armShakeOn == true) {
            liftArm.shakeArm();
        }
        */

        //System.out.println("armshaking:" + armShakeOn);

        /////////////////////////////////////////////////////////
        shooters.graphStuff();
        ballCollect.graphStuff();
        liftArm.graphStuff();


         /* 
        LimelightHelpers.PoseEstimate estimateFrontCam = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight-frcam");
        LimelightHelpers.PoseEstimate estimateBackCam = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight-bkcam");
       */
        /*
        //HAS TO SEE 2 TAGS OR MORE OTHERWISE NO ESTIMATES
        if (estimateFrontCam.tagCount >= 2) {
            Pose2d poseFront = estimateFrontCam.pose;

            System.out.println("Pose Front estimate: " + poseFront);
        }
             */
    }

    @Override
    public void teleopExit() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void testExit() {}

    @Override
    public void simulationPeriodic() {}
}
//alpha