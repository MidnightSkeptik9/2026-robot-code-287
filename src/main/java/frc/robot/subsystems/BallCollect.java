package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import static edu.wpi.first.units.Units.*;
import edu.wpi.first.wpilibj2.command.Subsystem;

public class BallCollect implements Subsystem {
    private TalonFX ballCollectMotor;

    private boolean collectingBalls;

    private boolean autoOn = false;

    /// CURRENT LIMIT VARIABLES ///
    private static final double ballCollectAutoCurrentLimit = 60;
    private static final double ballCollectTeleCurrentLimit = 60;
    /// ----------------------- ///
    
    private static final double ballCollectRollerRPS = 62;
    private static final double ballCollectRollerRPSAuto = 62;

    // make this global to the class so it can be accessed by other methods
    private TalonFXConfiguration configBallCollect = new TalonFXConfiguration();  

    public BallCollect() {
        ballCollectMotor = new TalonFX(0, "rio");
        
        collectingBalls = false;

        //37.5 rps for this
        //TalonFXConfiguration configBallCollect = new TalonFXConfiguration();

        // set PID

        //.05
        configBallCollect.Slot0.kP = 0.35;
        //2.857
        configBallCollect.Slot0.kI = 1;
        //.001
        configBallCollect.Slot0.kD = 0.001;


        // supply current limit for ball collection motor
        //configBallCollect.CurrentLimits.SupplyCurrentLimit = 5; // default: 80
        //configBallCollect.CurrentLimits.SupplyCurrentLimitEnable = true;
        // -----

        // apply config for pid, supply current config is applied via auto/teleop init functions

        //113 or 115 for 50 
        //configBallCollect.Slot0.kV = .0005;
        //configBallCollect.Slot0.kS = .2;
        ballCollectMotor.getConfigurator().apply(configBallCollect);
    }

    // set current limits

    public void applyBallCollectAutoConfigs() {
        configBallCollect.CurrentLimits.SupplyCurrentLimit = ballCollectAutoCurrentLimit; // default 80
        configBallCollect.CurrentLimits.SupplyCurrentLimitEnable = true;

        ballCollectMotor.getConfigurator().apply(configBallCollect);
    }

    public void applyBallCollectTeleopConfigs() {
        configBallCollect.CurrentLimits.SupplyCurrentLimit = ballCollectTeleCurrentLimit;
        configBallCollect.CurrentLimits.SupplyCurrentLimitEnable = true;

        ballCollectMotor.getConfigurator().apply(configBallCollect);
    }

    // ----

    /* 
    public void collectOnOrOff() {
        if(collectingBalls == false) {
            VelocityVoltage m_request = new VelocityVoltage(0);
        
            //37.5
            ballCollectMotor.setControl(m_request.withVelocity(40));
            collectingBalls = true;
        } else {
            //VelocityVoltage m_request = new VelocityVoltage(0);
        
            //ballCollectMotor.setControl(m_request.withVelocity(0));
            ballCollectMotor.stopMotor();
            collectingBalls = false;
        }
    }
    */

    public void collectOn() {
        if(autoOn == false) {
            VelocityVoltage m_request = new VelocityVoltage(0);
        
            //37.5

            // withVelocity() takes an RPS value
            ballCollectMotor.setControl(m_request.withVelocity(ballCollectRollerRPS)); // rollers RPM
            collectingBalls = true;
        }
    }

    public void collectOff() {
        if(autoOn == false) {
            ballCollectMotor.stopMotor();
            collectingBalls = false;
        }
        
    }

    public void collectAuto() {
        if(collectingBalls == false && autoOn == true) {
            VelocityVoltage m_request = new VelocityVoltage(0);
        
            //37.5
            
            ///
            /// TODO: run a test with the rps just below set really low
            /// run it with DS in autonomous with our auto path we would 
            /// normally use, then in teleop if the intake speed is different,
            /// change this because we need faster intake during auto
            /// 

            
            ballCollectMotor.setControl(m_request.withVelocity(ballCollectRollerRPSAuto));
            collectingBalls = true;
        } else if (collectingBalls == true && autoOn == true) {
            //VelocityVoltage m_request = new VelocityVoltage(0);
        
            //ballCollectMotor.setControl(m_request.withVelocity(0));
            ballCollectMotor.stopMotor();
            collectingBalls = false;
        }
    }

    public void setAutoOn(boolean on) {
        autoOn = on;
    }

    public boolean getAutoOn() {
        return autoOn;
    }

    public void graphStuff() {
        //Graph setup for ball collect motor
        double supplyCurrentBall = ballCollectMotor.getSupplyCurrent().getValueAsDouble();
        double velocityBall = ballCollectMotor.getVelocity().getValueAsDouble();
    
        AngularVelocity rpsBall = ballCollectMotor.getRotorVelocity().getValue();
        double dashRPSBall = rpsBall.in(RotationsPerSecond);

        SmartDashboard.putNumber(("CurrentBall"), supplyCurrentBall);
        SmartDashboard.putNumber("RPSBall", dashRPSBall);
    }
}
