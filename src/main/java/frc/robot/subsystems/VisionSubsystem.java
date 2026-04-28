package frc.robot.subsystems;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.Pigeon2;

import java.util.Optional;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.PoseEstimate;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class VisionSubsystem extends SubsystemBase {

    ///////////////////
    /// LIMELIGHT   ///
    ///////////////////

    private static final String FRONT_LL = "limelight-frcam";
    private static final String BACK_LL  = "limelight-bkcam";

    ///////////////////
    /// TAG FILTERS ///
    ///////////////////

    // Red alliance: only accept these tag IDs
    private static final int[] RED_ALLOWED_TAGS  = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 19, 20, 22};
    // Blue alliance: only accept these tag IDs
    private static final int[] BLUE_ALLOWED_TAGS = {1, 3, 4, 6, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32};

    ///////////////////
    /// FIELD       ///
    ///////////////////

    private static final double FIELD_LENGTH = 16.541;
    private static final double FIELD_WIDTH  = 8.211;

    ///////////////////
    /// HUB COORDS  ///
    ///////////////////

    private static final double HUB_RED_X  = 11.915394;
    private static final double HUB_RED_Y  = 4.034536;
    private static final double HUB_BLUE_X = 4.625594;
    private static final double HUB_BLUE_Y = 4.034536;

    ///////////////////
    /// RPS TABLE   ///
    ///////////////////

    // Distances are pose-reported meters, not tape measure
    private static final double[] DIST_METERS = {
        1.85, 2.15, 2.465, 2.768, 3.074, 3.393,
        3.99, 4.348, 4.589, 4.90, 5.27, 5.51,
    };

    // Normal shooting RPS
    private static final double[] RPS_VALUES = {
        -40.0, -42.0, -44.0, -46.0, -48.5, -50.5,
        -54.43, -57.25, -58.0, -63.0, -66.5, -71.5,
    };

    // Feed mode RPS, increased by 10 each to shoot over hub
    private static final double[] FEED_RPS_VALUES = {
        -44.0, -46.0, -48.0, -50.0, -52.5, -54.5,
        -58.43, -61.25, -62.0, -67.0, -70.5, -75.5,
    };

    ///////////////////
    /// LOOKAHEAD   ///
    ///////////////////

    private static final double AVG_DIST_METERS            = 2.0;
    private static final double FLIGHT_TIME_AT_AVG_SECONDS = 1.0;

    ///////////////////
    /// STARTUP     ///
    ///////////////////

    private static double STARTUP_HEADING_DEG = 0.0;

    ///////////////////
    /// FILTERS     ///
    ///////////////////

    private static final double MAX_ANGULAR_VELOCITY_DEG_PER_SEC = 360.0;

    // Kalman filter trust: lower = trust vision more
    // 9999999 for rotation = always ignore MT2 heading, use Pigeon2 only
    private static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS =
        VecBuilder.fill(0.0001, 0.0001, 9999999);
    private static final Matrix<N3, N1> MULTI_TAG_STD_DEVS =
        VecBuilder.fill(0.00005, 0.00005, 9999999);

    ///////////////////
    /// SEEDING     ///
    ///////////////////

    private static final int    SEED_FRAMES_REQUIRED       = 5;
    private static final double SEED_CONSISTENCY_THRESHOLD = 0.3;
    private double[] m_seedXBuffer  = new double[SEED_FRAMES_REQUIRED];
    private double[] m_seedYBuffer  = new double[SEED_FRAMES_REQUIRED];
    private int      m_seedFrameCount = 0;

    ///////////////////
    /// STATE       ///
    ///////////////////

    private final CommandSwerveDrivetrain m_drivetrain;
    private final Pigeon2 m_pigeon;
    private boolean m_hasSeededPose      = false;
    private boolean m_isRedAlliance      = false;
    private Pose2d  m_lastRawLimelightPose = null;
    private int     m_lastRawTagCount      = 0;

    /////////////////////
    /// CONSTRUCTOR   ///
    /////////////////////

    public VisionSubsystem(CommandSwerveDrivetrain drivetrain) {
        m_drivetrain = drivetrain;
        m_pigeon     = m_drivetrain.getPigeon2();

        Optional<DriverStation.Alliance> alliance = DriverStation.getAlliance();
        if (alliance.isPresent()) {
            STARTUP_HEADING_DEG = (alliance.get() == Alliance.Red) ? 0 : 180.0;
        }

        // Seed estimator with heading hint so MT2 can compute X/Y immediately.
        // X/Y placeholder gets overwritten once tags are seen.
        m_drivetrain.resetPose(new Pose2d(
            FIELD_LENGTH / 2.0,
            FIELD_WIDTH  / 2.0,
            Rotation2d.fromDegrees(STARTUP_HEADING_DEG)
        ));
    }

    //////////////////////
    /// SQUARE UP TAG  ///
    //////////////////////

    // Seed heading from a specific tag's pose. Point robot at tag, call once.
    public void squareUpToTag(int tagId) {
        PoseEstimate mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(FRONT_LL);

        if (mt2 == null || mt2.tagCount == 0) {
            SmartDashboard.putString("Vision/SquareUp", "FAILED tag " + tagId + " not visible");
            return;
        }

        boolean targetTagVisible = false;
        for (var fiducial : mt2.rawFiducials) {
            if (fiducial.id == tagId) { targetTagVisible = true; break; }
        }

        if (!targetTagVisible) {
            SmartDashboard.putString("Vision/SquareUp", "FAILED tag " + tagId + " not in frame");
            return;
        }

        m_drivetrain.resetPose(mt2.pose);
        m_hasSeededPose = true;

        SmartDashboard.putString("Vision/SquareUp",
            String.format("OK heading %.2f from tag %d",
                mt2.pose.getRotation().getDegrees(), tagId));
    }

    ///////////////////
    /// PERIODIC    ///
    ///////////////////

    @Override
    public void periodic() {
        m_isRedAlliance = DriverStation.getAlliance()
            .map(a -> a == Alliance.Red)
            .orElse(false);

        double headingDeg = m_drivetrain.getState().Pose.getRotation().getDegrees();

        // Reset each loop, updated by processLimelight if tags visible
        m_lastRawTagCount = 0;

        // Push heading to limelights BEFORE fetching estimates
        LimelightHelpers.SetRobotOrientation(FRONT_LL, headingDeg, 0, 0, 0, 0, 0);
        LimelightHelpers.SetRobotOrientation(BACK_LL,  headingDeg, 0, 0, 0, 0, 0);

        // Filter tags at the limelight pipeline level so disallowed tags never enter MT2
        int[] allowedTags = m_isRedAlliance ? RED_ALLOWED_TAGS : BLUE_ALLOWED_TAGS;
        LimelightHelpers.SetFiducialIDFiltersOverride(FRONT_LL, allowedTags);
        LimelightHelpers.SetFiducialIDFiltersOverride(BACK_LL,  allowedTags);

        processLimelight(FRONT_LL);
        processLimelight(BACK_LL);

        logData();
    }

    ////////////////////////
    /// PROCESS LIMELIGHT///
    ////////////////////////

    private void processLimelight(String name) {
        PoseEstimate mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(name);

        if (mt2 == null) {
            SmartDashboard.putString("Vision/" + name + "/Status", "OFFLINE");
            return;
        }
        if (mt2.tagCount == 0) {
            SmartDashboard.putString("Vision/" + name + "/Status", "NO_TAGS");
            return;
        }

        double spinDegPerSec = Math.abs(m_pigeon.getAngularVelocityZWorld().getValueAsDouble());
        if (spinDegPerSec > MAX_ANGULAR_VELOCITY_DEG_PER_SEC) {
            SmartDashboard.putString("Vision/" + name + "/Status", "SPINNING_TOO_FAST");
            return;
        }

        // Startup self-localization: collect N consistent frames before seeding
        if (!m_hasSeededPose && mt2.tagCount >= 1) {
            int idx = m_seedFrameCount % SEED_FRAMES_REQUIRED;
            m_seedXBuffer[idx] = mt2.pose.getX();
            m_seedYBuffer[idx] = mt2.pose.getY();
            m_seedFrameCount++;

            SmartDashboard.putNumber("Vision/SeedProgress", m_seedFrameCount);

            if (m_seedFrameCount >= SEED_FRAMES_REQUIRED) {
                double minX = m_seedXBuffer[0], maxX = m_seedXBuffer[0];
                double minY = m_seedYBuffer[0], maxY = m_seedYBuffer[0];
                for (int i = 1; i < SEED_FRAMES_REQUIRED; i++) {
                    minX = Math.min(minX, m_seedXBuffer[i]);
                    maxX = Math.max(maxX, m_seedXBuffer[i]);
                    minY = Math.min(minY, m_seedYBuffer[i]);
                    maxY = Math.max(maxY, m_seedYBuffer[i]);
                }

                boolean consistent = (maxX - minX) < SEED_CONSISTENCY_THRESHOLD
                                  && (maxY - minY) < SEED_CONSISTENCY_THRESHOLD;

                if (consistent) {
                    double avgX = 0, avgY = 0;
                    for (int i = 0; i < SEED_FRAMES_REQUIRED; i++) {
                        avgX += m_seedXBuffer[i];
                        avgY += m_seedYBuffer[i];
                    }
                    avgX /= SEED_FRAMES_REQUIRED;
                    avgY /= SEED_FRAMES_REQUIRED;

                    m_drivetrain.resetPose(new Pose2d(avgX, avgY, mt2.pose.getRotation()));
                    m_hasSeededPose = true;
                    SmartDashboard.putString("Vision/StartupSeed", String.format(
                        "SEEDED (%.2f, %.2f, %.1f)",
                        avgX, avgY, mt2.pose.getRotation().getDegrees()));
                } else {
                    m_seedFrameCount = 0;
                    SmartDashboard.putString("Vision/StartupSeed",
                        String.format("WAITING spread X:%.3f Y:%.3f need <%.3f",
                            maxX - minX, maxY - minY, SEED_CONSISTENCY_THRESHOLD));
                }
            }
        }

        Matrix<N3, N1> stdDevs = (mt2.tagCount >= 2) ? MULTI_TAG_STD_DEVS : SINGLE_TAG_STD_DEVS;
        m_drivetrain.addVisionMeasurement(
            mt2.pose,
            Utils.fpgaToCurrentTime(mt2.timestampSeconds),
            stdDevs
        );

        // Store best raw pose for shooting calculations
        if (m_lastRawLimelightPose == null || mt2.tagCount >= m_lastRawTagCount) {
            m_lastRawLimelightPose = mt2.pose;
            m_lastRawTagCount      = mt2.tagCount;
        }

        SmartDashboard.putString ("Vision/" + name + "/Status",    "OK");
        SmartDashboard.putNumber ("Vision/" + name + "/TagCount",  mt2.tagCount);
        SmartDashboard.putNumber ("Vision/" + name + "/AvgTagDist",mt2.avgTagDist);
        SmartDashboard.putNumber ("Vision/" + name + "/PoseX",     mt2.pose.getX());
        SmartDashboard.putNumber ("Vision/" + name + "/PoseY",     mt2.pose.getY());
        SmartDashboard.putNumber ("Vision/" + name + "/PoseTheta", mt2.pose.getRotation().getDegrees());
    }

    ////////////////////
    /// POSE RESETS  ///
    ////////////////////

    public void resetPose(Pose2d knownPose) {
        m_drivetrain.resetPose(knownPose);
        m_hasSeededPose = true;
    }

    public void resetHeadingOnly(double newHeadingDegrees) {
        Pose2d current = m_drivetrain.getState().Pose;
        m_drivetrain.resetPose(new Pose2d(
            current.getTranslation(),
            Rotation2d.fromDegrees(newHeadingDegrees)
        ));
    }

    public void triggerReseed() {
        m_hasSeededPose   = false;
        m_seedFrameCount  = 0;
    }

    ////////////////////
    /// POSE GETTERS ///
    ////////////////////

    public Pose2d     getEstimatedPose() { return m_drivetrain.getState().Pose; }
    public double     getX()             { return m_drivetrain.getState().Pose.getX(); }
    public double     getY()             { return m_drivetrain.getState().Pose.getY(); }
    public Rotation2d getHeading()       { return m_drivetrain.getState().Pose.getRotation(); }
    public double     getThetaDegrees()  { return getHeading().getDegrees(); }
    public double     getThetaRadians()  { return getHeading().getRadians(); }
    public boolean    hasSeededPose()    { return m_hasSeededPose; }
    public boolean    isRedAlliance()    { return m_isRedAlliance; }

    /////////////////////
    /// VELOCITY      ///
    /////////////////////

    // Robot velocity in field frame (vx toward red wall, vy toward north)
    private Translation2d getFieldRelativeVelocity() {
        ChassisSpeeds speeds     = m_drivetrain.getState().Speeds;
        double        headingRad = getThetaRadians();

        double fieldVy =  speeds.vxMetersPerSecond * Math.cos(headingRad)
                        - speeds.vyMetersPerSecond * Math.sin(headingRad);
        double fieldVx =  speeds.vxMetersPerSecond * Math.sin(headingRad)
                        + speeds.vyMetersPerSecond * Math.cos(headingRad);

        return new Translation2d(-fieldVx, fieldVy);
    }

    private double getFlightTime() {
        return (getDistanceToHub() / AVG_DIST_METERS) * FLIGHT_TIME_AT_AVG_SECONDS;
    }

    public Translation2d getPredictedPosition() {
        Translation2d currentPos = m_drivetrain.getState().Pose.getTranslation();
        Translation2d velocity   = getFieldRelativeVelocity();
        double        t          = getFlightTime();
        return currentPos.plus(new Translation2d(velocity.getX() * t, velocity.getY() * t));
    }

    /////////////////////
    /// HUB / DISTANCE///
    /////////////////////

    public Translation2d getHubTranslation() {
        return m_isRedAlliance
            ? new Translation2d(HUB_RED_X,  HUB_RED_Y)
            : new Translation2d(HUB_BLUE_X, HUB_BLUE_Y);
    }

    // Uses raw limelight pose when tags visible, fused pose as fallback
    private Translation2d getRawOrFusedPosition() {
        if (m_lastRawLimelightPose != null && m_lastRawTagCount > 0) {
            return m_lastRawLimelightPose.getTranslation();
        }
        return m_drivetrain.getState().Pose.getTranslation();
    }

    public double getDistanceToHub() {
        return getRawOrFusedPosition().getDistance(getHubTranslation());
    }

    public double getPredictedDistanceToHub() {
        return getPredictedPosition().getDistance(getHubTranslation());
    }

    ///////////////////
    /// AIM ANGLE   ///
    ///////////////////

    // Field-relative angle robot needs to face to aim at hub
    public double getAngleToHub() {
        Translation2d basePos   = getRawOrFusedPosition();
        Translation2d velocity  = getFieldRelativeVelocity();
        double        t         = getFlightTime();
        Translation2d predicted = basePos.plus(new Translation2d(
            velocity.getX() * t, velocity.getY() * t));
        Translation2d delta = getHubTranslation().minus(predicted);
        return Math.toDegrees(Math.atan2(delta.getY(), delta.getX()));
    }

    public double getRotationErrorToHub() {
        double error = getAngleToHub() - getThetaDegrees();
        while (error >  180.0) error -= 360.0;
        while (error < -180.0) error += 360.0;
        return error;  
        
    }

    ///////////////////
    /// SHOOTER RPS ///
    ///////////////////

    // Interpolate RPS from a given table at predicted distance
    private double interpolateRPS(double[] rpsTable) {
        double dist = getPredictedDistanceToHub();

        if (dist <= DIST_METERS[0])                    return rpsTable[0];
        if (dist >= DIST_METERS[DIST_METERS.length-1]) return rpsTable[rpsTable.length-1];

        for (int i = 0; i < DIST_METERS.length - 1; i++) {
            if (dist >= DIST_METERS[i] && dist <= DIST_METERS[i + 1]) {
                double t = (dist - DIST_METERS[i]) / (DIST_METERS[i + 1] - DIST_METERS[i]);
                return rpsTable[i] + t * (rpsTable[i + 1] - rpsTable[i]);
            }
        }
        return rpsTable[rpsTable.length - 1];
    }

    // Normal shot RPS based on distance to hub
    public double getShooterRPS() {
        return interpolateRPS(RPS_VALUES);
    }

    // Feed mode RPS, increased by 10 each to shoot over hub
    public double getFeedRPS() {
        return interpolateRPS(FEED_RPS_VALUES);
    }

    ///////////////////
    /// LOGGING     ///
    ///////////////////

    private void logData() {
        Pose2d        pose     = getEstimatedPose();
        Translation2d predicted = getPredictedPosition();
        Translation2d velocity  = getFieldRelativeVelocity();

        SmartDashboard.putNumber ("Vision/Fused/X",               pose.getX());
        SmartDashboard.putNumber ("Vision/Fused/Y",               pose.getY());
        SmartDashboard.putNumber ("Vision/Fused/ThetaDeg",        getThetaDegrees());
        SmartDashboard.putBoolean("Vision/HasSeededPose",         m_hasSeededPose);
        SmartDashboard.putBoolean("Vision/IsRedAlliance",         m_isRedAlliance);

        SmartDashboard.putNumber ("Vision/Velocity/FieldVx",      velocity.getX());
        SmartDashboard.putNumber ("Vision/Velocity/FieldVy",      velocity.getY());
        SmartDashboard.putNumber ("Vision/Velocity/Speed",
            Math.hypot(velocity.getX(), velocity.getY()));

        SmartDashboard.putNumber ("Vision/Predicted/X",           predicted.getX());
        SmartDashboard.putNumber ("Vision/Predicted/Y",           predicted.getY());
        SmartDashboard.putNumber ("Vision/Predicted/FlightTime",  getFlightTime());

        SmartDashboard.putBoolean("Vision/Hub/UsingRawLimelight", m_lastRawTagCount > 0);
        SmartDashboard.putNumber ("Vision/Hub/CurrentDist",       getDistanceToHub());
        SmartDashboard.putNumber ("Vision/Hub/PredictedDist",     getPredictedDistanceToHub());
        SmartDashboard.putNumber ("Vision/Hub/AngleToFace",       getAngleToHub());
        SmartDashboard.putNumber ("Vision/Hub/RotationError",     getRotationErrorToHub());
        SmartDashboard.putNumber ("Vision/Hub/ShooterRPS",        getShooterRPS());
        SmartDashboard.putNumber ("Vision/Hub/FeedRPS",           getFeedRPS());
        SmartDashboard.putNumber ("Vision/Hub/TargetX",           getHubTranslation().getX());
        SmartDashboard.putNumber ("Vision/Hub/TargetY",           getHubTranslation().getY());
    }
}