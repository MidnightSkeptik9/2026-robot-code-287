package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.Subsystem;

public class IntakeSystems implements Subsystem {
    //Intake motors
    private TalonFX deckMotor;  // deck belts
    private TalonFX intakeBase; // small shooter rollers (the black rubber ones)

    private boolean intakeOn;

    /// CURRENT LIMIT VARIABLES ///
    
    // deck motor
    private static final double intakeDeckAutoCurrentLimit = 60;
    private static final double intakeDeckTeleCurrentLimit = 40;

    // intake base motor
    private static final double intakeBaseAutoCurrentLimit = 60;
    private static final double intakeBaseTeleCurrentLimit = 40;
    /// ----------------------- ///
    /// 
    /// TODO: make function to set auto configs and apply them in robot.java i believe
    
    private TalonFXConfiguration configDeck = new TalonFXConfiguration();
    private TalonFXConfiguration configBase = new TalonFXConfiguration();

    public IntakeSystems() {
        deckMotor = new TalonFX(1, "rio");
        intakeBase = new TalonFX(6, "rio");

        intakeOn = false;

        //TalonFXConfiguration configDeck = new TalonFXConfiguration();
        // configDeck.CurrentLimits.SupplyCurrentLimit = 40;
        // configDeck.CurrentLimits.SupplyCurrentLimitEnable = true;

        configDeck.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        deckMotor.getConfigurator().apply(configDeck);

        //TalonFXConfiguration configBase = new TalonFXConfiguration();
        // configBase.CurrentLimits.SupplyCurrentLimit = 40;
        // configBase.CurrentLimits.SupplyCurrentLimitEnable = true;

        configBase.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        intakeBase.getConfigurator().apply(configBase);
    }

    public void intakeOnOrOff(boolean on, boolean shooterReady) {
        //turn intake on or off accounting for shooter rps (shooterReady)

        if (on == true && shooterReady == true) {
            // if on and shooters are ready
            deckMotor.setControl(new DutyCycleOut(-1));
            intakeBase.setControl(new DutyCycleOut(-1));

            intakeOn = true;
        } else {
            // any other condition
            deckMotor.setControl(new DutyCycleOut(0));
            intakeBase.setControl(new DutyCycleOut(0));

            intakeOn = false;
        }
    }

    public boolean isIntakeOn() {
        return intakeOn;
    }

    // configuration for auto and teleop

    public void applyIntakeSystemsAutoConfigs() {

        // config for base motor
        configBase.CurrentLimits.SupplyCurrentLimit = intakeBaseAutoCurrentLimit;
        configBase.CurrentLimits.SupplyCurrentLimitEnable = true;

        // config for deck motor
        configDeck.CurrentLimits.SupplyCurrentLimit = intakeDeckAutoCurrentLimit;
        configDeck.CurrentLimits.SupplyCurrentLimitEnable = true;

        // apply configs
        intakeBase.getConfigurator().apply(configBase);
        deckMotor.getConfigurator().apply(configDeck);
    }

    public void applyIntakeSystemsTeleopConfigs() {
        
        // config for base motor
        configBase.CurrentLimits.SupplyCurrentLimit = intakeBaseTeleCurrentLimit;
        configBase.CurrentLimits.SupplyCurrentLimitEnable = true;

        // config for deck motor
        configDeck.CurrentLimits.SupplyCurrentLimit = intakeDeckTeleCurrentLimit;
        configDeck.CurrentLimits.SupplyCurrentLimitEnable = true;

        // apply configs
        intakeBase.getConfigurator().apply(configBase);
        deckMotor.getConfigurator().apply(configDeck);
    }
}
