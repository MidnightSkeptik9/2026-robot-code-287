package frc.robot.subsystems;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.AngularVelocity;
import static edu.wpi.first.units.Units.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class LiftArm {

    private TalonFX ballControlArm; // this is the arm motor
    
    private boolean processing;
    private boolean tuckedArm;
    private boolean shakeTuckedArm;
    private boolean atFloor = false;

    // CURRENT LIMIT VARIABLES
    private static final double liftArmAutoCurrentLimit = 60;
    private static final double liftArmTeleCurrentLimit = 40;
    // -----------------------

    private TalonFXConfiguration configBallArm = new TalonFXConfiguration();

    public LiftArm() {
        ballControlArm = new TalonFX(5, "rio");
        processing = false;
        tuckedArm = true;
        
        shakeTuckedArm = false;

        // TalonFXConfiguration configBallArm = new TalonFXConfiguration();

        //forward max limit
        configBallArm.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        configBallArm.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 18.57;

        //backward max limit
        configBallArm.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        configBallArm.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 0; 

        // configBallArm.CurrentLimits.SupplyCurrentLimit = 40;
        // configBallArm.CurrentLimits.SupplyCurrentLimitEnable = true;

        //PID to slow as reach target
        configBallArm.Slot0.kP = .35;
        configBallArm.Slot0.kI = 0.003;
        configBallArm.Slot0.kD = 0.001;
        //.09 works for 15rps, .07 for 5rps, .1 for 30rps
        configBallArm.Slot0.kV = 0.1;

        MotionMagicConfigs mm = configBallArm.MotionMagic;
        mm.MotionMagicCruiseVelocity = 75;
        mm.MotionMagicAcceleration = 100;
        mm.MotionMagicJerk = 500;
        
        ballControlArm.getConfigurator().apply(configBallArm);
    }

    public void applyLiftArmAutoConfigs() {
        configBallArm.CurrentLimits.SupplyCurrentLimit = liftArmAutoCurrentLimit;
        configBallArm.CurrentLimits.SupplyCurrentLimitEnable = true;

        ballControlArm.getConfigurator().apply(configBallArm);
    }

    public void applyLiftArmTeleConfigs() {
        configBallArm.CurrentLimits.SupplyCurrentLimit = liftArmTeleCurrentLimit;
        configBallArm.CurrentLimits.SupplyCurrentLimitEnable = true;

        ballControlArm.getConfigurator().apply(configBallArm);
    }

    public void moveAllTheWay() {
        System.out.println("Move Arm");
        //System.out.println("lift position: " + ballControlArm.getPosition().getValueAsDouble());

        //currently at 0 and not moving
        //processing == false && && ballControlArm.getPosition().getValueAsDouble() >= 18.07
        if(tuckedArm == false) {
            //processing = true;
            tuckedArm = true;
            processing = false;
            shakeTuckedArm = false;

            //System.out.println("move to tuck");
            MotionMagicVoltage request = new MotionMagicVoltage(0);
            ballControlArm.setControl(request.withPosition(0));
        }
        //processing == false && && ballControlArm.getPosition().getValueAsDouble() <= .5
        else if (tuckedArm == true) {
            tuckedArm = false;
            processing = false;
            shakeTuckedArm = false;
            //processing = true;

            //System.out.println("move to collect");
            MotionMagicVoltage request = new MotionMagicVoltage(0);
            ballControlArm.setControl(request.withPosition(18.57));
        }
        /*else if (processing == true && tuckedArm == false) {
            if (ballControlArm.getPosition().getValueAsDouble() <= 1) {
                //System.out.println("completed tuck");
                processing = false;
                tuckedArm = true;
            }
        }
        else if (processing == true && tuckedArm == true) {
            if (ballControlArm.getPosition().getValueAsDouble() >= 17) {
                //System.out.println("completed collect");
                processing = false;
                tuckedArm = false;
            }
        }*/
    }

    public void jiggle(boolean on) {
        if(on == true) {
            //processing = true;

            //System.out.println("move to tuck");
            MotionMagicVoltage request = new MotionMagicVoltage(0);
            ballControlArm.setControl(request.withPosition(10)); // default 9
        }
        //processing == false && && ballControlArm.getPosition().getValueAsDouble() <= .5
        else if (on == false) {
            //processing = true;

            tuckedArm = false;
            shakeTuckedArm = false;
            processing = false;
            //System.out.println("move to collect");
            MotionMagicVoltage request = new MotionMagicVoltage(0);
            ballControlArm.setControl(request.withPosition(18.57));
        }
    }

    public void shakeArm() {
        System.out.println("arm position: " + ballControlArm.getPosition().getValueAsDouble());
        System.out.println("processing bool " + processing);
        System.out.println("shakeTuckedArm bool " + shakeTuckedArm);
        //currently at 0 and not moving
        if(processing == false && shakeTuckedArm == false) {
            processing = true;

            System.out.println("move to tuck");
            MotionMagicVoltage request = new MotionMagicVoltage(0);
            ballControlArm.setControl(request.withPosition(16));
        }
        else if (processing == false && shakeTuckedArm == true) {
            processing = true;

            System.out.println("move to collect");
            MotionMagicVoltage request = new MotionMagicVoltage(0);
            ballControlArm.setControl(request.withPosition(18.57));
        }
        else if (processing == true && shakeTuckedArm == false) {
            if (ballControlArm.getPosition().getValueAsDouble() <= 16.75) {
                System.out.println("completed tuck");
                processing = false;
                shakeTuckedArm = true;
            }
        }
        else if (processing == true && shakeTuckedArm == true) {
            if (ballControlArm.getPosition().getValueAsDouble() >= 18) {
                System.out.println("completed collect");
                processing = false;
                shakeTuckedArm = false;
            }
        }
    }

    public void returnToCollect() {
        processing = false;
        tuckedArm = false;
        shakeTuckedArm = false;
        
        MotionMagicVoltage request = new MotionMagicVoltage(0);
        ballControlArm.setControl(request.withPosition(18.57));
    }

    public void graphStuff() {
        //Graph stuff
        double supplyCurrent = ballControlArm.getSupplyCurrent().getValueAsDouble();
        double velocity = ballControlArm.getVelocity().getValueAsDouble();

        AngularVelocity rps = ballControlArm.getRotorVelocity().getValue();
        double dashRPS = rps.in(RotationsPerSecond);

        SmartDashboard.putNumber(("CurrentLiftArm"), supplyCurrent);
        SmartDashboard.putNumber("RPSLiftArm", dashRPS);
    }

    public void zero() {
        ballControlArm.setPosition(0.0);
    }
}
