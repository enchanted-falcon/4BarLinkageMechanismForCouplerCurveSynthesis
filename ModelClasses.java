import java.util.*;

/**
 * ModelClasses.java
 * Pure data structures used throughout the synthesis engine.
 * No algorithm logic, no Swing dependencies.
 */
public class ModelClasses {

    /** Immutable 2-D point. */
    public record Pt(double x, double y) {
        public double distTo(Pt o)  { return Math.hypot(x-o.x, y-o.y); }
        public double dist2To(Pt o) { double dx=x-o.x,dy=y-o.y; return dx*dx+dy*dy; }
        public Pt plus (Pt o){ return new Pt(x+o.x, y+o.y); }
        public Pt minus(Pt o){ return new Pt(x-o.x, y-o.y); }
        public Pt scale(double s){ return new Pt(x*s, y*s); }
        public Pt perp(){ return new Pt(-y, x); }
        public double norm(){ return Math.hypot(x,y); }
        public Pt unit(){ double n=norm(); return n<1e-14?new Pt(0,0):new Pt(x/n,y/n); }
        public double cross(Pt o){ return x*o.y - y*o.x; }
    }

    /** Line in Ax+By+C=0 form. */
    public record GLine(double A, double B, double C) {}

    /** Kinematic pose for animation. */
    public static class Pose {
        public Pt A, B, P;
        public double phi, psi;
        public boolean ok = false;
    }

    /** Four-bar mechanism — link lengths, coupler offset, world frame, crank angles. */
    public static class Mech {
        public double g, a, b, c, ux, uy, x0, y0, gamma;
        public double[] theta;
        public Pt refA, refB, refC;

        public Mech copy() {
            Mech m=new Mech();
            m.g=g; m.a=a; m.b=b; m.c=c; m.ux=ux; m.uy=uy;
            m.x0=x0; m.y0=y0; m.gamma=gamma;
            m.refA=refA; m.refB=refB; m.refC=refC;
            if(theta!=null) m.theta=theta.clone();
            return m;
        }

        public double[] toVec() {
            double[] v=new double[SynthesisEngine.BASE_DOF+theta.length];
            v[0]=g; v[1]=a; v[2]=b; v[3]=c; v[4]=ux; v[5]=uy;
            v[6]=x0; v[7]=y0; v[8]=gamma;
            for(int i=0;i<theta.length;i++) v[SynthesisEngine.BASE_DOF+i]=theta[i];
            return v;
        }

        public static Mech fromVec(double[] v, int nPts) {
            Mech m=new Mech();
            m.g=v[0]; m.a=v[1]; m.b=v[2]; m.c=v[3]; m.ux=v[4]; m.uy=v[5];
            m.x0=v[6]; m.y0=v[7]; m.gamma=v[8];
            m.theta=Arrays.copyOfRange(v, SynthesisEngine.BASE_DOF, SynthesisEngine.BASE_DOF+nPts);
            return m;
        }
    }

    /** Complex helper for stable loop closure. */
    public static class C {
        public final double re, im;
        public C(double re, double im){ this.re=re; this.im=im; }
        public C add(C o){ return new C(re+o.re, im+o.im); }
        public C sub(C o){ return new C(re-o.re, im-o.im); }
        public C scale(double s){ return new C(re*s, im*s); }
        public double abs(){ return Math.hypot(re,im); }
        public static C expi(double a){ return new C(Math.cos(a), Math.sin(a)); }
    }

    /** Synthesis result — mechanism + coupler curve + fitting diagnostics. */
    public static class SynthResult {
        public Mech     mech;
        public double   rmse, maxErr;
        public List<Pt> curve;
        public List<Pt> fitted;
        public int      pairI, pairJ;
        public String   label;
    }

    /** Container for a fully-constructed solver candidate (one A-branch combination). */
    public static class SolverCandidate {
        public List<Pt> A, Bpos, C;
        public Pt B1, HC, HR, point2, point4;
        public double crankLen, couplerLen, rockerLen, groundLen;
        public double rockerError, poseError, branchScore;
    }
}
