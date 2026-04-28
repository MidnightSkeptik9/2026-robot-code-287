package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Subsystem;
import static edu.wpi.first.units.Units.*;
import frc.robot.LimelightHelpers;

public class Shooter implements Subsystem{
    //Shooter motors
    private TalonFX rightShooter;  // these motor names are simple
    private TalonFX middleShooter;
    private TalonFX leftShooter;

    private double outputShooters;
    private boolean shooterOn;

    //ADJUSTING SHOOTERS CHANGING NUMBERS.... Value = .113 for rps 50
    private double kVValue;
    private double rpsValue;
    //changing rps by 1 changes kv by 1/3 aka .333

    // CURRENT LIMIT VARIABLES
    private static final double rightShooterAutoCurrentLimit = 60;
    private static final double rightShooterTeleCurrentLimit = 60;
    
    private static final double middleShooterAutoCurrentLimit = 60;
    private static final double middleShooterTeleCurrentLimit = 60;

    private static final double leftShooterAutoCurrentLimit = 60;
    private static final double leftShooterTeleCurrentLimit = 60;
    // -----------------------

    // acceptable rps range +/-
    private static final double acceptableRpsRange = 4;

    public static double fullFieldFerryRps = 70;
    public boolean fullFieldFerry = false;

    // configurators
    private TalonFXConfiguration configRight = new TalonFXConfiguration();
    private TalonFXConfiguration configMiddle = new TalonFXConfiguration();
    private TalonFXConfiguration configLeft = new TalonFXConfiguration();

    public Shooter() {
        //initialize motors
        rightShooter = new TalonFX(4, "rio");
        middleShooter = new TalonFX(3, "rio");
        leftShooter = new TalonFX(2, "rio");

        outputShooters = 0;
        shooterOn = false;

        kVValue = .110;
        rpsValue = -45; // 45

        //PID Loops for Shooter Motors
        
        configRight.Slot0.kP = .5;
        configRight.Slot0.kI = 0;
        configRight.Slot0.kD = 0.001;

        // configRight.CurrentLimits.SupplyCurrentLimit = 40;
        // configRight.CurrentLimits.SupplyCurrentLimitEnable = true;
        
        //113 or 115 for 50 
        configRight.Slot0.kV = kVValue;
        configRight.Slot0.kS = .2;
        configRight.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        rightShooter.getConfigurator().apply(configRight);

        
        configMiddle.Slot0.kP = .5;
        configMiddle.Slot0.kI = 0;
        configMiddle.Slot0.kD = 0.001;

        // configMiddle.CurrentLimits.SupplyCurrentLimit = 40;
        // configMiddle.CurrentLimits.SupplyCurrentLimitEnable = true;

        //113 or 115 for 50 
        configMiddle.Slot0.kV = kVValue;
        configMiddle.Slot0.kS = .2;
        configMiddle.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        middleShooter.getConfigurator().apply(configMiddle);

        
        configLeft.Slot0.kP = .5;
        configLeft.Slot0.kI = 0;
        configLeft.Slot0.kD = 0.001;

        // configLeft.CurrentLimits.SupplyCurrentLimit = 40;
        // configLeft.CurrentLimits.SupplyCurrentLimitEnable = true;

        //113 or 115 for 50 
        configLeft.Slot0.kV = kVValue;
        configLeft.Slot0.kS = .2;
        configLeft.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        leftShooter.getConfigurator().apply(configLeft);
    }

    public void applyShooterAutoConfigs() {
        // set right shooter auto current limit
        configRight.CurrentLimits.SupplyCurrentLimit = rightShooterAutoCurrentLimit;
        configRight.CurrentLimits.SupplyCurrentLimitEnable = true;

        // set middle shooter auto current limit
        configMiddle.CurrentLimits.SupplyCurrentLimit = middleShooterAutoCurrentLimit;
        configMiddle.CurrentLimits.SupplyCurrentLimitEnable = true;

        // set left shooter auto current limit
        configLeft.CurrentLimits.SupplyCurrentLimit = leftShooterAutoCurrentLimit;
        configLeft.CurrentLimits.SupplyCurrentLimitEnable = true;

        // apply configs
        rightShooter.getConfigurator().apply(configRight);
        middleShooter.getConfigurator().apply(configMiddle);
        leftShooter.getConfigurator().apply(configLeft);
    }

    public void applyShooterTeleConfigs() {
        // set right shooter tele current limit
        configRight.CurrentLimits.SupplyCurrentLimit = rightShooterTeleCurrentLimit;
        configRight.CurrentLimits.SupplyCurrentLimitEnable = true;

        // set middle shooter tele current limit
        configMiddle.CurrentLimits.SupplyCurrentLimit = middleShooterTeleCurrentLimit;
        configMiddle.CurrentLimits.SupplyCurrentLimitEnable = true;

        // set left shooter tele current limit
        configLeft.CurrentLimits.SupplyCurrentLimit = leftShooterTeleCurrentLimit;
        configLeft.CurrentLimits.SupplyCurrentLimitEnable = true;

        // apply configs
        rightShooter.getConfigurator().apply(configRight);
        middleShooter.getConfigurator().apply(configMiddle);
        leftShooter.getConfigurator().apply(configLeft);
    }

    public void setRPS(double rpsShooter) {
        // use the full field ferry rps regardless when FFF is enabled
        rpsValue = (fullFieldFerry) ? fullFieldFerryRps : rpsShooter;  // pass to VelocityVoltage
    }

    public void shooterOnOrOff(boolean on) {
        if (on == true) {
            VelocityVoltage m_request = new VelocityVoltage(0);
        
            rightShooter.setControl(m_request.withVelocity(rpsValue));
            middleShooter.setControl(m_request.withVelocity(rpsValue));
            leftShooter.setControl(m_request.withVelocity(rpsValue));
            shooterOn = true;
        }

        else if (on == false) {
            rightShooter.stopMotor();
            middleShooter.stopMotor();
            leftShooter.stopMotor();
            shooterOn = false;
        }
    }

    public boolean isShooterOn() { return shooterOn; }

    public boolean areShootersReady() {

        /* / ! \  PLEASE TEST THE TOLERANCE VALUE / ! \ */

        // how to get the rps as a double
        //double rps = rightShooter.getRotorVelocity().getValueAsDouble();

        double rightShooterActualRps  = rightShooter.getRotorVelocity().getValueAsDouble();
        double middleShooterActualRps = middleShooter.getRotorVelocity().getValueAsDouble();
        double leftShooterActualRps   = leftShooter.getRotorVelocity().getValueAsDouble();

        double[] rps = {
            leftShooterActualRps,
            middleShooterActualRps,
            rightShooterActualRps
        };

        // loop through the table to check the rps values
        for (double v : rps) {
            if (Math.abs(v - rpsValue) > acceptableRpsRange) {
                return false;
            }
        }
        return true;
    }

    @Deprecated
    public double getShooterRPS(double ty) {
        double[] tyValues = {20.53, 8.26, .569, -4.48, -8.1595};
        double[] rpsValues = {-37, -42, -44, -45, -46};

        for (int i = 0; i < tyValues.length - 1; i++) {
            if(ty <= tyValues[i] && ty >= tyValues[i+1]) {
                double t = (ty-tyValues[i]) / (tyValues[i+1] - tyValues[i]);

                return rpsValues[i] + t * (rpsValues[i+1] - rpsValues[i]);
            }
        }
        return rpsValues[rpsValues.length - 1];
    }

    @Deprecated
    public void increaseRPS() {
        if (shooterOn == true) {
            rpsValue -= .5;
            kVValue -= .000165;

            VelocityVoltage m_request = new VelocityVoltage(0);
        
            rightShooter.setControl(m_request.withVelocity(rpsValue));
            middleShooter.setControl(m_request.withVelocity(rpsValue));
            leftShooter.setControl(m_request.withVelocity(rpsValue));
        }
    }

    @Deprecated
    public void decreaseRPS() {
        if (shooterOn == true) {
            rpsValue += .5;
            kVValue += .000165;
           
            VelocityVoltage m_request = new VelocityVoltage(0);
        
            rightShooter.setControl(m_request.withVelocity(rpsValue));
            middleShooter.setControl(m_request.withVelocity(rpsValue));
            leftShooter.setControl(m_request.withVelocity(rpsValue));
        }
    }

    public void graphStuff() {
        //Graph setup stuff for Right Motor
        double supplyCurrentRight = rightShooter.getSupplyCurrent().getValueAsDouble();
        double velocityRight = rightShooter.getVelocity().getValueAsDouble();
    
        AngularVelocity rpsRight = rightShooter.getRotorVelocity().getValue();
        double dashRPSRight = rpsRight.in(RotationsPerSecond);

        SmartDashboard.putNumber(("Theoretical RPS"), rpsValue);

        SmartDashboard.putNumber(("CurrentRight"), supplyCurrentRight);
        SmartDashboard.putNumber("RPSRight", dashRPSRight);

        //Graph setup stuff for Middle Shooter
        double supplyCurrentMiddle = middleShooter.getSupplyCurrent().getValueAsDouble();
        double velocityMiddle = middleShooter.getVelocity().getValueAsDouble();
    
        AngularVelocity rpsMiddle = middleShooter.getRotorVelocity().getValue();
        double dashRPSMiddle = rpsMiddle.in(RotationsPerSecond);

        SmartDashboard.putNumber(("CurrentMiddle"), supplyCurrentMiddle);
        SmartDashboard.putNumber("RPSMiddle", dashRPSMiddle);

        //Graph setup stuff for Left Motor
        double supplyCurrentLeft = leftShooter.getSupplyCurrent().getValueAsDouble();
        double velocityLeft = leftShooter.getVelocity().getValueAsDouble();
    
        AngularVelocity rpsLeft = leftShooter.getRotorVelocity().getValue();
        double dashRPSLeft = rpsLeft.in(RotationsPerSecond);

        SmartDashboard.putNumber(("CurrentLeft"), supplyCurrentLeft);
        SmartDashboard.putNumber("RPSLeft", dashRPSLeft);

        SmartDashboard.putNumber("RPSunadjusted", rpsValue);
    }
}