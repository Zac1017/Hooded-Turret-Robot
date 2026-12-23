package java.frc.robot.subsystems;

public class Hopper extends SubsystemBase {
    private final TalonFX kRollerMotors = new TalonFX(0);

    private final VelocityDutyCycle closedLoop = new VelocityDutyCycle(0.0d).withEnableFOC;

    public enum HopperState {


    }
    
    public Hopper(){
        TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
    }
}