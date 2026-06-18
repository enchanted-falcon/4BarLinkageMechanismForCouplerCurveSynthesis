import java.util.*;

/**
 * MechanismAPI.java
 * Clean public API wrapping SynthesisEngine for use by the HTTP server.
 */
public class MechanismAPI {

    /**
     * Run synthesis for the given target points (4 or 5).
     * Returns a list of SynthResult sorted by RMSE ascending.
     */
    public static List<ModelClasses.SynthResult> generateMechanisms(List<ModelClasses.Pt> targets) {
        return SynthesisEngine.synthesizeAll(targets);
    }

    /**
     * Generate the coupler curve for a given mechanism.
     * @param m       the mechanism
     * @param samples number of samples (at least 40 used internally)
     */
    public static List<ModelClasses.Pt> generateCurve(ModelClasses.Mech m, int samples) {
        return SynthesisEngine.generateCurve(m, samples);
    }

    /**
     * Compute the kinematic pose (A, B, P positions) at a given crank angle theta.
     * @param m     mechanism
     * @param theta crank angle in radians
     * @param prevB previous rocker position (for branch tracking), may be null
     * @return Pose with ok=true if valid, ok=false if the linkage cannot reach that angle
     */
    public static ModelClasses.Pose getPose(ModelClasses.Mech m, double theta, ModelClasses.Pt prevB) {
        ModelClasses.Pose p = new ModelClasses.Pose();
        SynthesisEngine.poseAt(m, theta, prevB, p);
        return p;
    }

    /** Convenience overload without prevB. */
    public static ModelClasses.Pose getPose(ModelClasses.Mech m, double theta) {
        return getPose(m, theta, null);
    }
}
