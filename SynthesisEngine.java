import java.util.*;

/**
 * SynthesisEngine.java
 * Contains ALL algorithmic code extracted from the original me252_synthesis.java.
 * Logic and formulas are UNCHANGED. Swing/UI code removed.
 *
 * Includes: geometry primitives, solver, synthesis (4-pt & 5-pt),
 * kinematics, refinement, curve generation, RMSE computation.
 */
public class SynthesisEngine {

    // ═══════════════════════════════════════════════════════════════════════
    //  CONSTANTS
    // ═══════════════════════════════════════════════════════════════════════

    static final double MIN_LINK      = 1e-3;
    static double       SCALE_NORM    = 1.0;
    static final int    N_HC_STEPS    = 40;
    static final double HC_SWEEP      = 3.0;
    static final int    N_R_STEPS     = 8;
    static final int    N_r_STEPS     = 8;
    static final double ROCKER_TOL    = 2.0;
    static final double R_FACTOR_MIN  = 0.5;
    static final double R_FACTOR_MAX  = 2.5;
    static final double r_FACTOR_MIN  = 0.10;
    static final double r_FACTOR_MAX  = 1.20;
    public static final int    BASE_DOF        = 9;
    static final double MIN_THETA_GAP   = 1e-4;
    static final double REFINE_RMSE_TOL = 1e-9;
    static final int    SA_ITERS_REFINE = 400;
    static final int    NM_ITERS_REFINE = 400;
    static final int    REFINE_SEED_TRIES = 8;

    // Convenience type aliases
    static ModelClasses.Pt Pt(double x, double y){ return new ModelClasses.Pt(x,y); }

    // ═══════════════════════════════════════════════════════════════════════
    //  GEOMETRY PRIMITIVES  (exact port of geometry.py)
    // ═══════════════════════════════════════════════════════════════════════

    static ModelClasses.GLine perpendicularBisector(ModelClasses.Pt P, ModelClasses.Pt Q) {
        double mx=(P.x()+Q.x())/2, my=(P.y()+Q.y())/2;
        double dx=Q.x()-P.x(), dy=Q.y()-P.y();
        double A=dx, B=dy, C=-(A*mx+B*my);
        return new ModelClasses.GLine(A,B,C);
    }

    static ModelClasses.Pt lineLineIntersection(ModelClasses.GLine l1, ModelClasses.GLine l2) {
        double det=l1.A()*l2.B()-l2.A()*l1.B();
        if(Math.abs(det)<1e-10) return null;
        double x=(-l1.C()*l2.B()+l2.C()*l1.B())/det;
        double y=(-l1.A()*l2.C()+l2.A()*l1.C())/det;
        return new ModelClasses.Pt(x,y);
    }

    static ModelClasses.Pt[] circleCircleIntersection(ModelClasses.Pt c1, double r1,
                                                       ModelClasses.Pt c2, double r2) {
        double dx=c2.x()-c1.x(), dy=c2.y()-c1.y(), d=Math.hypot(dx,dy);
        if(d<1e-10 || d>r1+r2+1e-10 || d<Math.abs(r1-r2)-1e-10)
            return new ModelClasses.Pt[0];
        double a=(r1*r1-r2*r2+d*d)/(2*d);
        double h2=r1*r1-a*a; if(h2<0) h2=0;
        double h=Math.sqrt(h2);
        double mx=c1.x()+a*dx/d, my=c1.y()+a*dy/d;
        double px=h*dy/d, py=h*dx/d;
        ModelClasses.Pt p1=new ModelClasses.Pt(mx+px, my-py);
        ModelClasses.Pt p2=new ModelClasses.Pt(mx-px, my+py);
        if(Math.abs(h)<1e-10) return new ModelClasses.Pt[]{p1};
        return new ModelClasses.Pt[]{p1,p2};
    }

    static ModelClasses.Pt circumcenter(ModelClasses.Pt P1, ModelClasses.Pt P2, ModelClasses.Pt P3) {
        ModelClasses.GLine l1=perpendicularBisector(P1,P2);
        ModelClasses.GLine l2=perpendicularBisector(P2,P3);
        return lineLineIntersection(l1,l2);
    }

    static ModelClasses.Pt rigidTransformFromSegment(ModelClasses.Pt srcOrigin, ModelClasses.Pt srcTarget,
                                                       ModelClasses.Pt dstOrigin, ModelClasses.Pt dstTarget,
                                                       ModelClasses.Pt point) {
        double sdx=srcTarget.x()-srcOrigin.x(), sdy=srcTarget.y()-srcOrigin.y();
        double slen=Math.hypot(sdx,sdy);
        if(slen<1e-10) return dstOrigin;
        double sex=sdx/slen, sey=sdy/slen;
        double seyx=-sey, seyy=sex;

        double lpx=point.x()-srcOrigin.x(), lpy=point.y()-srcOrigin.y();
        double lu=lpx*sex +lpy*sey;
        double lv=lpx*seyx+lpy*seyy;

        double ddx=dstTarget.x()-dstOrigin.x(), ddy=dstTarget.y()-dstOrigin.y();
        double dlen=Math.hypot(ddx,ddy);
        if(dlen<1e-10) return dstOrigin;
        double dex=ddx/dlen, dey=ddy/dlen;
        double deyx=-dey, deyy=dex;

        return new ModelClasses.Pt(dstOrigin.x() + lu*dex + lv*deyx,
                                   dstOrigin.y() + lu*dey + lv*deyy);
    }

    static ModelClasses.Pt congruentTransform(ModelClasses.Pt Cref, ModelClasses.Pt Aref,
                                               ModelClasses.Pt HR,
                                               ModelClasses.Pt Cnew, ModelClasses.Pt Anew) {
        double dxRef=Aref.x()-Cref.x(), dyRef=Aref.y()-Cref.y();
        double angRef=Math.atan2(dyRef,dxRef);
        double dxNew=Anew.x()-Cnew.x(), dyNew=Anew.y()-Cnew.y();
        double angNew=Math.atan2(dyNew,dxNew);
        double delta=angNew-angRef;
        double hbx=HR.x()-Cref.x(), hby=HR.y()-Cref.y();
        double ca=Math.cos(delta), sa=Math.sin(delta);
        return new ModelClasses.Pt(ca*hbx-sa*hby+Cnew.x(), sa*hbx+ca*hby+Cnew.y());
    }

    static double[] normalize(double vx, double vy) {
        double mag=Math.hypot(vx,vy);
        if(mag<1e-10) return new double[]{0,0};
        return new double[]{vx/mag,vy/mag};
    }

    static double angleBetweenVectors(double v1x, double v1y, double v2x, double v2y) {
        double a=Math.atan2(v2y,v2x)-Math.atan2(v1y,v1x);
        while(a>Math.PI)  a-=2*Math.PI;
        while(a<-Math.PI) a+=2*Math.PI;
        return a;
    }

    static ModelClasses.Pt rotatePoint(ModelClasses.Pt P, ModelClasses.Pt center, double angle) {
        double dx=P.x()-center.x(), dy=P.y()-center.y();
        double ca=Math.cos(angle), sa=Math.sin(angle);
        return new ModelClasses.Pt(ca*dx-sa*dy+center.x(), sa*dx+ca*dy+center.y());
    }

    static ModelClasses.Pt pointOnPerpBisector(ModelClasses.Pt P, ModelClasses.Pt Q, double t) {
        double mx=(P.x()+Q.x())/2, my=(P.y()+Q.y())/2;
        double dx=Q.x()-P.x(), dy=Q.y()-P.y();
        double[]perp=normalize(-dy,dx);
        return new ModelClasses.Pt(mx+t*perp[0], my+t*perp[1]);
    }

    // ═══════════════════════════════════════════════════════════════════════
    //  CORE SOLVER PRIMITIVES
    // ═══════════════════════════════════════════════════════════════════════

    @SuppressWarnings("unchecked")
    static List<ModelClasses.Pt>[] candidateSets(List<ModelClasses.Pt> C,
                                                   ModelClasses.Pt HC, double R, double r) {
        List<ModelClasses.Pt>[] sets = new List[C.size()];
        for(int i=0;i<C.size();i++){
            ModelClasses.Pt[] hits=circleCircleIntersection(C.get(i),r,HC,R);
            if(hits.length==0) return null;
            sets[i]=Arrays.asList(hits);
        }
        return sets;
    }

    static double[] fitCircle(List<ModelClasses.Pt> pts) {
        int n=pts.size();
        ModelClasses.Pt bestCenter=null;
        double bestRadius=Double.NaN, bestError=Double.MAX_VALUE;
        for(int i=0;i<n;i++) for(int j=i+1;j<n;j++) for(int k=j+1;k<n;k++){
            ModelClasses.Pt c=circumcenter(pts.get(i),pts.get(j),pts.get(k));
            if(c==null||!Double.isFinite(c.x())) continue;
            double sumR=0;
            for(ModelClasses.Pt p:pts) sumR+=c.distTo(p);
            double mean=sumR/n;
            double spread=0;
            for(ModelClasses.Pt p:pts) spread=Math.max(spread,Math.abs(c.distTo(p)-mean));
            if(spread<bestError){bestError=spread;bestCenter=c;bestRadius=mean;}
        }
        if(bestCenter==null) return null;
        return new double[]{bestCenter.x(),bestCenter.y(),bestRadius,bestError};
    }

    static double poseError(List<ModelClasses.Pt> A, List<ModelClasses.Pt> Bpos,
                             List<ModelClasses.Pt> C,
                             ModelClasses.Pt refA, ModelClasses.Pt refB, ModelClasses.Pt refC) {
        double couplerLen=refA.distTo(refB);
        double maxErr=0;
        for(int i=0;i<A.size();i++){
            maxErr=Math.max(maxErr, Math.abs(A.get(i).distTo(Bpos.get(i))-couplerLen));
            ModelClasses.Pt mapped=rigidTransformFromSegment(refA,refB, A.get(i),Bpos.get(i), refC);
            maxErr=Math.max(maxErr, mapped.distTo(C.get(i)));
        }
        return maxErr;
    }

    static ModelClasses.SolverCandidate buildSolutionFromAPoints(
            List<ModelClasses.Pt> C, ModelClasses.Pt[] A,
            ModelClasses.Pt HC, double branchBias) {
        if(A.length<4) return null;
        ModelClasses.Pt point2=congruentTransform(C.get(0),A[0], HC, C.get(1),A[1]);
        ModelClasses.Pt point4=congruentTransform(C.get(0),A[0], HC, C.get(3),A[3]);
        ModelClasses.Pt B1=circumcenter(HC,point2,point4);
        if(B1==null||!Double.isFinite(B1.x())) return null;

        List<ModelClasses.Pt> Bpos=new ArrayList<>(A.length);
        for(int i=0;i<A.length;i++)
            Bpos.add(rigidTransformFromSegment(A[0],C.get(0), A[i],C.get(i), B1));

        double[] fc=fitCircle(Bpos);
        if(fc==null) return null;
        ModelClasses.Pt HR=new ModelClasses.Pt(fc[0],fc[1]);
        double rockerLen=fc[2], rockerError=fc[3];

        List<ModelClasses.Pt> Alist=Arrays.asList(A);
        double pe=poseError(Alist,Bpos,C, A[0],B1,C.get(0));
        double score=rockerError*1000.0+pe*200.0;

        if(Math.abs(branchBias)>1e-6){
            ModelClasses.Pt tgt=pointOnPerpBisector(Bpos.get(0),Bpos.get(2),branchBias);
            score+=HR.distTo(tgt)*0.02;
        }

        ModelClasses.SolverCandidate sc=new ModelClasses.SolverCandidate();
        sc.A=Alist; sc.Bpos=Bpos; sc.B1=B1;
        sc.HC=HC; sc.HR=HR;
        sc.crankLen=HC.distTo(A[0]);
        sc.couplerLen=A[0].distTo(B1);
        sc.rockerLen=rockerLen;
        sc.groundLen=HC.distTo(HR);
        sc.rockerError=rockerError;
        sc.poseError=pe;
        sc.branchScore=score;
        sc.point2=point2; sc.point4=point4;
        sc.C=C;
        return sc;
    }

    static ModelClasses.SolverCandidate searchSolution(List<ModelClasses.Pt> C,
                                                         ModelClasses.Pt HC,
                                                         double R, double r, double bias) {
        List<ModelClasses.Pt>[] cands=candidateSets(C,HC,R,r);
        if(cands==null) return null;
        int n=C.size(); int[] indices=new int[n]; int[] sizes=new int[n];
        for(int i=0;i<n;i++) sizes[i]=cands[i].size();
        ModelClasses.SolverCandidate best=null;
        outer:
        while(true){
            ModelClasses.Pt[] A=new ModelClasses.Pt[n];
            for(int i=0;i<n;i++) A[i]=cands[i].get(indices[i]);
            ModelClasses.SolverCandidate cand=buildSolutionFromAPoints(C,A,HC,bias);
            if(cand!=null && (best==null||cand.branchScore<best.branchScore))
                best=cand;
            int pos=n-1;
            while(pos>=0){ indices[pos]++; if(indices[pos]<sizes[pos]) break; indices[pos]=0; pos--; }
            if(pos<0) break outer;
        }
        if(best==null) return null;
        if(best.rockerError>ROCKER_TOL) return null;
        return best;
    }

    // ═══════════════════════════════════════════════════════════════════════
    //  AUTO-RADII
    // ═══════════════════════════════════════════════════════════════════════

    static double[] autoComputeRadii(List<ModelClasses.Pt> C, ModelClasses.Pt HC) {
        double dmin=Double.MAX_VALUE,dmax=0,dsum=0;
        for(ModelClasses.Pt c:C){double d=HC.distTo(c);dmin=Math.min(dmin,d);dmax=Math.max(dmax,d);dsum+=d;}
        double davg=dsum/C.size();
        double R=Math.max(davg*0.95,40.0);
        double r=Math.max((dmax-dmin)*0.65+25.0, davg*0.22);
        for(ModelClasses.Pt c:C){
            double d=HC.distTo(c);
            if(d<Math.abs(R-r)) r=Math.abs(R-d)+5.0;
            if(d>R+r)           r=d-R+5.0;
        }
        return new double[]{R,r};
    }

    // ═══════════════════════════════════════════════════════════════════════
    //  MODE A — 4-POINT SYNTHESIS
    // ═══════════════════════════════════════════════════════════════════════

    static ModelClasses.SolverCandidate solve4Point(List<ModelClasses.Pt> C4,
                                                     ModelClasses.Pt HC,
                                                     double R, double r, double bias) {
        return searchSolution(C4,HC,R,r,bias);
    }

    static ModelClasses.SolverCandidate sweep4Point(List<ModelClasses.Pt> pts,
                                                     int pi, int pj, int pk, int pl) {
        computeNorm(pts);
        List<ModelClasses.Pt> C4=Arrays.asList(pts.get(pi),pts.get(pj),pts.get(pk),pts.get(pl));
        ModelClasses.Pt Pi=pts.get(pi), Pk=pts.get(pk);
        ModelClasses.SolverCandidate best=null;

        ModelClasses.Pt midHC=pointOnPerpBisector(Pi,Pk,0.0);
        double[]rr=autoComputeRadii(C4,midHC);

        for(int hi=0;hi<N_HC_STEPS;hi++){
            double t=SCALE_NORM*(hi-(N_HC_STEPS-1)/2.0)/(N_HC_STEPS/2.0)*HC_SWEEP;
            ModelClasses.Pt HC=pointOnPerpBisector(Pi,Pk,t);
            double[]rrHC=autoComputeRadii(C4,HC);
            double Rhc=rrHC[0], rhc=rrHC[1];

            for(int ri=0;ri<N_R_STEPS;ri++){
                double R=Rhc*(R_FACTOR_MIN+(R_FACTOR_MAX-R_FACTOR_MIN)*ri/(N_R_STEPS-1));
                for(int rii=0;rii<N_r_STEPS;rii++){
                    double r=rhc*(r_FACTOR_MIN+(r_FACTOR_MAX-r_FACTOR_MIN)*rii/(N_r_STEPS-1));
                    ModelClasses.SolverCandidate sc=solve4Point(C4,HC,R,r,0.0);
                    if(sc!=null&&(best==null||sc.branchScore<best.branchScore)) best=sc;
                }
            }
        }
        return best;
    }

    // ═══════════════════════════════════════════════════════════════════════
    //  MODE B — 5-POINT SYNTHESIS (Point-Position Reduction)
    // ═══════════════════════════════════════════════════════════════════════

    static ModelClasses.SolverCandidate sweep5Point(List<ModelClasses.Pt> pts,
                                                     int p1, int p5,
                                                     int p2, int p3,
                                                     int p4) {
        computeNorm(pts);
        ModelClasses.GLine c15=perpendicularBisector(pts.get(p1),pts.get(p5));
        ModelClasses.GLine c23=perpendicularBisector(pts.get(p2),pts.get(p3));
        ModelClasses.Pt reductionPivot=lineLineIntersection(c15,c23);
        if(reductionPivot==null||!Double.isFinite(reductionPivot.x())) return null;

        ModelClasses.Pt C1=pts.get(p1),C5=pts.get(p5),C2=pts.get(p2),C3=pts.get(p3);
        double[]v15=normalize(-(C5.y()-C1.y()), C5.x()-C1.x());
        double[]v23=normalize(-(C3.y()-C2.y()), C3.x()-C2.x());
        double overlayAngle=angleBetweenVectors(v15[0],v15[1],v23[0],v23[1]);

        List<ModelClasses.Pt> reducedSeed=Arrays.asList(C1,C2,C3,pts.get(p4));

        ModelClasses.Pt C1prime=rotatePoint(reducedSeed.get(0),reductionPivot,overlayAngle);
        ModelClasses.Pt C2prime=rotatePoint(reducedSeed.get(1),reductionPivot,overlayAngle);
        List<ModelClasses.Pt> reducedPts=Arrays.asList(C1prime,C2prime,reducedSeed.get(2),reducedSeed.get(3));

        double[]rrHC=autoComputeRadii(reducedPts,reductionPivot);
        ModelClasses.SolverCandidate redSol=null;
        for(int ri=0;ri<N_R_STEPS;ri++){
            double R=rrHC[0]*(R_FACTOR_MIN+(R_FACTOR_MAX-R_FACTOR_MIN)*ri/(N_R_STEPS-1));
            for(int rii=0;rii<N_r_STEPS;rii++){
                double r=rrHC[1]*(r_FACTOR_MIN+(r_FACTOR_MAX-r_FACTOR_MIN)*rii/(N_r_STEPS-1));
                ModelClasses.SolverCandidate sc=solve4Point(reducedPts,reductionPivot,R,r,0.0);
                if(sc!=null&&(redSol==null||sc.branchScore<redSol.branchScore)) redSol=sc;
            }
        }
        if(redSol==null) return null;

        ModelClasses.Pt A1=redSol.A.get(0);
        double Rbig=redSol.HC.distTo(A1);
        double rSmall=A1.distTo(reducedPts.get(0));
        ModelClasses.Pt HC5=redSol.HC;
        ModelClasses.Pt[] A5cands=circleCircleIntersection(pts.get(p5),rSmall,HC5,Rbig);
        if(A5cands.length==0) return null;

        ModelClasses.Pt A0=redSol.A.get(0), A1r=redSol.A.get(1);
        double refSide=normaliseAngle(
            Math.atan2(A1r.y()-HC5.y(),A1r.x()-HC5.x())
           -Math.atan2(A0.y()-HC5.y(), A0.x()-HC5.x()));
        ModelClasses.Pt A5=A5cands[0];
        double bestDiff=Double.MAX_VALUE;
        for(ModelClasses.Pt cand:A5cands){
            double ang=normaliseAngle(
                Math.atan2(cand.y()-HC5.y(),cand.x()-HC5.x())
               -Math.atan2(A0.y()-HC5.y(), A0.x()-HC5.x()));
            double diff=Math.abs(ang-refSide);
            if(diff<bestDiff){bestDiff=diff;A5=cand;}
        }

        ModelClasses.Pt B5=rigidTransformFromSegment(redSol.A.get(0),reducedPts.get(0),
                                                       A5,pts.get(p5), redSol.B1);

        List<ModelClasses.Pt> Afull=new ArrayList<>(redSol.A); Afull.add(A5);
        List<ModelClasses.Pt> Bfull=new ArrayList<>(redSol.Bpos); Bfull.add(B5);

        ModelClasses.SolverCandidate sc5=new ModelClasses.SolverCandidate();
        sc5.A=Afull; sc5.Bpos=Bfull; sc5.B1=redSol.B1;
        sc5.HC=HC5; sc5.HR=redSol.HR;
        sc5.crankLen=redSol.crankLen; sc5.couplerLen=redSol.couplerLen;
        sc5.rockerLen=redSol.rockerLen; sc5.groundLen=redSol.groundLen;
        sc5.rockerError=redSol.rockerError; sc5.poseError=redSol.poseError;
        sc5.branchScore=redSol.branchScore;
        sc5.point2=redSol.point2; sc5.point4=redSol.point4;
        List<ModelClasses.Pt> Cfull=Arrays.asList(reducedPts.get(0),reducedPts.get(1),
                                                   reducedPts.get(2),reducedPts.get(3),pts.get(p5));
        sc5.C=Cfull;
        return sc5;
    }

    static double normaliseAngle(double a){
        while(a>Math.PI)  a-=2*Math.PI;
        while(a<-Math.PI) a+=2*Math.PI;
        return a;
    }

    // ═══════════════════════════════════════════════════════════════════════
    //  MECH ASSEMBLY FROM SolverCandidate
    // ═══════════════════════════════════════════════════════════════════════

    static ModelClasses.Mech assembleMechFromCandidate(ModelClasses.SolverCandidate sc,
                                                        List<ModelClasses.Pt> origPts,
                                                        int[] perm) {
        int n=perm.length;
        ModelClasses.Pt HC=sc.HC, HR=sc.HR, B1=sc.B1;

        double g=HC.distTo(HR);
        double a=HC.distTo(sc.A.get(0));
        double b=sc.A.get(0).distTo(B1);
        double c=B1.distTo(HR);
        if(g<MIN_LINK||a<MIN_LINK||b<MIN_LINK||c<MIN_LINK) return null;

        double gamma=Math.atan2(HR.y()-HC.y(), HR.x()-HC.x());
        double x0=HC.x(), y0=HC.y();

        double cg=Math.cos(gamma), sg=Math.sin(gamma);
        double[]theta=new double[n];
        for(int k=0;k<n;k++){
            ModelClasses.Pt Ak=sc.A.get(k);
            double dx=Ak.x()-x0, dy=Ak.y()-y0;
            double lx= cg*dx+sg*dy, ly=-sg*dx+cg*dy;
            theta[k]=Math.atan2(ly,lx);
        }

        ModelClasses.Mech m=new ModelClasses.Mech();
        m.g=g; m.a=a; m.b=b; m.c=c;
        m.x0=x0; m.y0=y0; m.gamma=gamma; m.theta=theta;
        m.refA=sc.A.get(0);
        m.refB=B1;
        m.refC=origPts.get(perm[0]);

        ModelClasses.Pt A0w=sc.A.get(0), B0w=B1, C0w=origPts.get(perm[0]);
        ModelClasses.Pt A0L=worldToLocal(m,A0w), B0L=worldToLocal(m,B0w), C0L=worldToLocal(m,C0w);
        double phi0=Math.atan2(B0L.y()-A0L.y(),B0L.x()-A0L.x());
        double c0=Math.cos(phi0), s0=Math.sin(phi0);
        double dcx=C0L.x()-A0L.x(), dcy=C0L.y()-A0L.y();
        m.ux=c0*dcx+s0*dcy;
        m.uy=-s0*dcx+c0*dcy;

        if(!isValidMech(m,n)) return null;
        return m;
    }

    // ═══════════════════════════════════════════════════════════════════════
    //  KINEMATICS
    // ═══════════════════════════════════════════════════════════════════════

    public static boolean poseAt(ModelClasses.Mech m, double th,
                                  ModelClasses.Pt prevB, ModelClasses.Pose out) {
        ModelClasses.Pt AL  = new ModelClasses.Pt(m.a*Math.cos(th), m.a*Math.sin(th));
        ModelClasses.Pt O4L = new ModelClasses.Pt(m.g, 0.0);
        double dx=O4L.x()-AL.x(), dy=O4L.y()-AL.y(), d=Math.hypot(dx,dy);
        if(d<1e-14||d>m.b+m.c||d<Math.abs(m.b-m.c)){out.ok=false;return false;}
        double alpha=(m.b*m.b-m.c*m.c+d*d)/(2.0*d);
        double h=Math.sqrt(Math.max(0.0,m.b*m.b-alpha*alpha));
        ModelClasses.Pt mid=new ModelClasses.Pt(AL.x()+alpha*dx/d,AL.y()+alpha*dy/d);
        ModelClasses.Pt B1=new ModelClasses.Pt(mid.x()+h*(-dy/d),mid.y()+h*(dx/d));
        ModelClasses.Pt B2=new ModelClasses.Pt(mid.x()-h*(-dy/d),mid.y()-h*(dx/d));
        ModelClasses.Pt prevBL=(prevB==null)?null:worldToLocal(m,prevB);
        ModelClasses.Pt BI;
        if(prevBL==null){
            BI=(B1.y()>=B2.y()?B1:B2);
        }else{
            double prevPsi=Math.atan2(prevBL.y()-O4L.y(),prevBL.x()-O4L.x());
            double psi1=Math.atan2(B1.y()-O4L.y(),B1.x()-O4L.x());
            double psi2=Math.atan2(B2.y()-O4L.y(),B2.x()-O4L.x());
            double d1=Math.abs(normaliseAngle(psi1-prevPsi));
            double d2=Math.abs(normaliseAngle(psi2-prevPsi));
            BI=(d1<=d2?B1:B2);
        }
        double phi=Math.atan2(BI.y()-AL.y(), BI.x()-AL.x());
        double psi=Math.atan2(BI.y()-O4L.y(), BI.x()-O4L.x());
        double[]la=new double[2];
        if(!solveLoopAngles(m,th,phi,psi,la)){la[0]=phi;la[1]=psi;}
        phi=la[0]; psi=la[1];
        ModelClasses.C zA=new ModelClasses.C(AL.x(),AL.y());
        ModelClasses.C zBa=zA.add(ModelClasses.C.expi(phi).scale(m.b));
        ModelClasses.C zBb=new ModelClasses.C(m.g,0.0).add(ModelClasses.C.expi(psi).scale(m.c));
        ModelClasses.C zB=zBa.add(zBb).scale(0.5);
        double cp=Math.cos(phi), sp=Math.sin(phi);
        ModelClasses.Pt PL=new ModelClasses.Pt(AL.x()+m.ux*cp-m.uy*sp, AL.y()+m.ux*sp+m.uy*cp);
        out.A=localToWorld(m,AL);
        out.B=localToWorld(m,new ModelClasses.Pt(zB.re,zB.im));
        out.P=localToWorld(m,PL);
        out.phi=phi; out.psi=psi; out.ok=true;
        return true;
    }

    static boolean solveLoopAngles(ModelClasses.Mech m, double th,
                                    double phi0, double psi0, double[]out){
        ModelClasses.C zA=ModelClasses.C.expi(th).scale(m.a);
        ModelClasses.C zO4=new ModelClasses.C(m.g,0.0);
        double phi=phi0, psi=psi0;
        for(int i=0;i<24;i++){
            ModelClasses.C f=zA.add(ModelClasses.C.expi(phi).scale(m.b))
                               .sub(zO4.add(ModelClasses.C.expi(psi).scale(m.c)));
            if(f.abs()<1e-13){out[0]=phi;out[1]=psi;return true;}
            double j11=-m.b*Math.sin(phi),j12=m.c*Math.sin(psi);
            double j21= m.b*Math.cos(phi),j22=-m.c*Math.cos(psi);
            double det=j11*j22-j12*j21;
            if(Math.abs(det)<1e-14) return false;
            phi+=0.8*((-f.re)*j22-j12*(-f.im))/det;
            psi+=0.8*(j11*(-f.im)-(-f.re)*j21)/det;
        }
        out[0]=phi;out[1]=psi;
        return ModelClasses.C.expi(th).scale(m.a).add(ModelClasses.C.expi(phi).scale(m.b))
               .sub(new ModelClasses.C(m.g,0.0).add(ModelClasses.C.expi(psi).scale(m.c))).abs()<1e-8;
    }

    public static ModelClasses.Pt localToWorld(ModelClasses.Mech m, ModelClasses.Pt p){
        double cg=Math.cos(m.gamma), sg=Math.sin(m.gamma);
        return new ModelClasses.Pt(m.x0+cg*p.x()-sg*p.y(), m.y0+sg*p.x()+cg*p.y());
    }

    static ModelClasses.Pt worldToLocal(ModelClasses.Mech m, ModelClasses.Pt p){
        double cg=Math.cos(m.gamma), sg=Math.sin(m.gamma);
        double dx=p.x()-m.x0, dy=p.y()-m.y0;
        return new ModelClasses.Pt(cg*dx+sg*dy,-sg*dx+cg*dy);
    }

    static int[] thetaOrder(double[]theta){
        Integer[]idx=new Integer[theta.length];
        for(int i=0;i<theta.length;i++) idx[i]=i;
        Arrays.sort(idx,(i,j)->Double.compare(theta[i],theta[j]));
        int[]ord=new int[theta.length];for(int i=0;i<theta.length;i++) ord[i]=idx[i];return ord;
    }

    static ModelClasses.Pose[] solveTargetPoses(ModelClasses.Mech m){
        int n=m.theta.length;ModelClasses.Pose[]poses=new ModelClasses.Pose[n];
        int[]ord=thetaOrder(m.theta);
        ModelClasses.Pt prevB=null;double prevTh=0;boolean hp=false;
        for(int r=0;r<n;r++){
            int idx=ord[r];double th=m.theta[idx];ModelClasses.Pose p=new ModelClasses.Pose();
            if(!hp){if(!poseAt(m,th,null,p))return null;}
            else{
                double dth=th-prevTh;
                int steps=Math.max(1,(int)Math.ceil(Math.abs(dth)/(Math.PI/18.0)));
                ModelClasses.Pt tB=prevB;ModelClasses.Pose sp=null;
                for(int s=1;s<=steps;s++){
                    double tsi=prevTh+dth*s/steps;ModelClasses.Pose tmp=new ModelClasses.Pose();
                    if(!poseAt(m,tsi,tB,tmp))return null;
                    tB=tmp.B;sp=tmp;
                }
                p=sp;
            }
            poses[idx]=p;prevB=p.B;prevTh=th;hp=true;
        }
        return poses;
    }

    static double[] curveThetaBounds(ModelClasses.Mech m){
        if(m==null||m.theta==null||m.theta.length==0) return new double[]{0,2*Math.PI};
        int[]ord=thetaOrder(m.theta);
        double lo=m.theta[ord[0]],hi=m.theta[ord[ord.length-1]];
        if(!Double.isFinite(lo)||!Double.isFinite(hi)) return new double[]{0,2*Math.PI};
        if(hi-lo<2*Math.PI) hi=lo+2*Math.PI;
        return new double[]{lo,hi};
    }

    public static List<ModelClasses.Pt> generateCurve(ModelClasses.Mech m, int samples){
        int n=Math.max(40,samples);List<ModelClasses.Pt>pts=new ArrayList<>(n+8);
        double[]b=curveThetaBounds(m);double thS=b[0],thE=b[1];
        if(thE<=thS+1e-12) thE=thS+2*Math.PI;
        ModelClasses.Pose[]tPoses=solveTargetPoses(m);
        List<Double>wt=new ArrayList<>();List<ModelClasses.Pose>wp=new ArrayList<>();
        wt.add(thS);wp.add(null);
        if(m.theta!=null&&m.theta.length>0&&tPoses!=null){
            int[]ord=thetaOrder(m.theta);
            for(int k=0;k<ord.length;k++){
                int idx=ord[k];double th=m.theta[idx];
                if(th<=thS+1e-12||th>=thE-1e-12) continue;
                if(!wt.isEmpty()&&Math.abs(th-wt.get(wt.size()-1))<1e-12)
                    wp.set(wp.size()-1,tPoses[idx]);
                else{wt.add(th);wp.add(tPoses[idx]);}
            }
        }
        wt.add(thE);wp.add(null);
        ModelClasses.Pt prevB=null;ModelClasses.Pose p0=new ModelClasses.Pose();
        if(tPoses!=null&&m.theta!=null&&m.theta.length>0){
            int[]ord=thetaOrder(m.theta);int mi=ord[0];
            if(Math.abs(m.theta[mi]-thS)<1e-10){
                ModelClasses.Pose a2=tPoses[mi];pts.add(a2.P);prevB=a2.B;p0=a2;
            }else if(poseAt(m,thS,null,p0)){pts.add(p0.P);prevB=p0.B;}
            else return pts;
        }else if(poseAt(m,thS,null,p0)){pts.add(p0.P);prevB=p0.B;}
        else return pts;
        double span=thE-thS;
        for(int seg=0;seg<wt.size()-1;seg++){
            double t0=wt.get(seg),t1=wt.get(seg+1);ModelClasses.Pose ae=wp.get(seg+1);
            if(t1<=t0+1e-14) continue;
            int ss=Math.max(2,(int)Math.round(n*(t1-t0)/span));
            for(int s=1;s<=ss;s++){
                boolean atEnd=(s==ss);ModelClasses.Pose p;
                if(atEnd&&ae!=null&&ae.ok)p=ae;
                else{p=new ModelClasses.Pose();double th=t0+(t1-t0)*s/ss;if(!poseAt(m,th,prevB,p))continue;}
                pts.add(p.P);prevB=p.B;
            }
        }
        return pts;
    }

    static boolean isValidMech(ModelClasses.Mech m, int n){
        if(m==null||m.theta==null||m.theta.length!=n) return false;
        if(!Double.isFinite(m.g)||!Double.isFinite(m.a)||!Double.isFinite(m.b)||!Double.isFinite(m.c)) return false;
        if(!Double.isFinite(m.ux)||!Double.isFinite(m.uy)) return false;
        if(!Double.isFinite(m.x0)||!Double.isFinite(m.y0)||!Double.isFinite(m.gamma)) return false;
        if(m.g<MIN_LINK||m.a<MIN_LINK||m.b<MIN_LINK||m.c<MIN_LINK) return false;
        for(int i=0;i<n;i++) if(!Double.isFinite(m.theta[i])) return false;
        return true;
    }

    static double normalizeAngle(double a){
        while(a<=-Math.PI)a+=2*Math.PI;while(a>Math.PI)a-=2*Math.PI;return a;
    }
    static double clamp(double v,double lo,double hi){return Math.max(lo,Math.min(hi,v));}

    static void computeNorm(List<ModelClasses.Pt>tgts){
        double xmn=1e18,xmx=-1e18,ymn=1e18,ymx=-1e18;
        for(ModelClasses.Pt p:tgts){xmn=Math.min(xmn,p.x());xmx=Math.max(xmx,p.x());ymn=Math.min(ymn,p.y());ymx=Math.max(ymx,p.y());}
        SCALE_NORM=Math.max(1e-3,Math.hypot(xmx-xmn,ymx-ymn));
    }

    // ═══════════════════════════════════════════════════════════════════════
    //  HIGH-ACCURACY REFINEMENT
    // ═══════════════════════════════════════════════════════════════════════

    static double sq(double v){return v*v;}
    static double ss(double[]v){double s=0;for(double x:v)s+=x*x;return s;}
    static double maxAbs(double[]v){double mx=0;for(double x:v)mx=Math.max(mx,Math.abs(x));return mx;}

    static void normalizeTheta(double[]t){
        for(int i=0;i<t.length;i++) if(!Double.isFinite(t[i])) t[i]=0;
    }

    static ModelClasses.Mech sanitize(ModelClasses.Mech m){
        ModelClasses.Mech s=m.copy();
        s.g=Math.max(MIN_LINK,s.g); s.a=Math.max(MIN_LINK,s.a);
        s.b=Math.max(MIN_LINK,s.b); s.c=Math.max(MIN_LINK,s.c);
        s.gamma=normalizeAngle(s.gamma);
        normalizeTheta(s.theta);
        return s;
    }

    static double objective(ModelClasses.Mech m, List<ModelClasses.Pt>targets){
        if(!isValidMech(m,targets.size())) return 1e18;
        ModelClasses.Pose[]poses=solveTargetPoses(m); if(poses==null) return 1e18;
        double posErr=0;
        for(int i=0;i<targets.size();i++) posErr+=poses[i].P.dist2To(targets.get(i));
        double tPen=0;
        int n=targets.size();
        if(n>=2){
            int[]ord=thetaOrder(m.theta);
            double mean=(m.theta[ord[n-1]]-m.theta[ord[0]])/Math.max(1,n-1);
            for(int i=1;i<n;i++){
                double dt=m.theta[ord[i]]-m.theta[ord[i-1]];
                tPen+=sq(dt-mean);
                if(dt<MIN_THETA_GAP) tPen+=1e3*sq(MIN_THETA_GAP-dt);
            }
        }
        return (posErr+1e-10*tPen)/(SCALE_NORM*SCALE_NORM);
    }

    static double[] posResiduals(ModelClasses.Mech m, List<ModelClasses.Pt>tgts){
        if(!isValidMech(m,tgts.size())) return null;
        double[]r=new double[2*tgts.size()];
        ModelClasses.Pose[]poses=solveTargetPoses(m); if(poses==null) return null;
        for(int i=0;i<tgts.size();i++){
            r[2*i]  =(poses[i].P.x()-tgts.get(i).x())/SCALE_NORM;
            r[2*i+1]=(poses[i].P.y()-tgts.get(i).y())/SCALE_NORM;
        }
        return r;
    }

    static double posCost(ModelClasses.Mech m, List<ModelClasses.Pt>t){
        double[]r=posResiduals(m,t);return r==null?1e18:ss(r);
    }

    static ModelClasses.Mech randomGuess(List<ModelClasses.Pt>tgts, Random rng){
        double xmn=1e18,xmx=-1e18,ymn=1e18,ymx=-1e18,xs=0,ys=0;
        for(ModelClasses.Pt p:tgts){xmn=Math.min(xmn,p.x());xmx=Math.max(xmx,p.x());ymn=Math.min(ymn,p.y());ymx=Math.max(ymx,p.y());xs+=p.x();ys+=p.y();}
        double span=Math.max(1e-3,Math.max(xmx-xmn,ymx-ymn));
        double cx=xs/tgts.size(),cy=ys/tgts.size();
        ModelClasses.Mech m=new ModelClasses.Mech();
        m.g=span*(0.6+1.4*rng.nextDouble()); m.a=span*(0.08+0.6*rng.nextDouble());
        m.b=span*(0.4+1.2*rng.nextDouble());  m.c=span*(0.4+1.2*rng.nextDouble());
        m.ux=span*(-0.6+1.2*rng.nextDouble()); m.uy=span*(-0.6+1.2*rng.nextDouble());
        m.x0=cx+span*(-0.5+rng.nextDouble()); m.y0=cy+span*(-0.5+rng.nextDouble());
        m.gamma=-Math.PI+2*Math.PI*rng.nextDouble();
        int n=tgts.size(); m.theta=new double[n];
        double lo=rng.nextDouble()*Math.PI, hi=lo+Math.PI*(0.6+0.8*rng.nextDouble());
        for(int i=0;i<n;i++) m.theta[i]=lo+(hi-lo)*i/Math.max(1,n-1);
        normalizeTheta(m.theta);
        return m;
    }

    static ModelClasses.Mech mutate(ModelClasses.Mech m, Random rng, double temp){
        ModelClasses.Mech n=m.copy(); double s=Math.max(0.002,temp/120.0);
        n.g=clamp(n.g+n.g*0.25*s*rng.nextGaussian(),MIN_LINK,2000);
        n.a=clamp(n.a+n.a*0.25*s*rng.nextGaussian(),MIN_LINK,2000);
        n.b=clamp(n.b+n.b*0.25*s*rng.nextGaussian(),MIN_LINK,2000);
        n.c=clamp(n.c+n.c*0.25*s*rng.nextGaussian(),MIN_LINK,2000);
        double ps=Math.max(n.b,n.c)*0.25*s;
        n.ux+=ps*rng.nextGaussian(); n.uy+=ps*rng.nextGaussian();
        n.x0+=SCALE_NORM*0.18*s*rng.nextGaussian(); n.y0+=SCALE_NORM*0.18*s*rng.nextGaussian();
        n.gamma=normalizeAngle(n.gamma+0.35*s*rng.nextGaussian());
        for(int i=0;i<n.theta.length;i++) n.theta[i]+=0.6*s*rng.nextGaussian();
        normalizeTheta(n.theta);
        return n;
    }

    static double evalVec(double[]v, List<ModelClasses.Pt>tgts, int nPts){
        double[]vv=v.clone();
        vv[0]=Math.max(MIN_LINK,vv[0]);vv[1]=Math.max(MIN_LINK,vv[1]);
        vv[2]=Math.max(MIN_LINK,vv[2]);vv[3]=Math.max(MIN_LINK,vv[3]);
        vv[8]=normalizeAngle(vv[8]);
        double[]th=Arrays.copyOfRange(vv,BASE_DOF,BASE_DOF+nPts);
        normalizeTheta(th);System.arraycopy(th,0,vv,BASE_DOF,nPts);
        return objective(ModelClasses.Mech.fromVec(vv,nPts),tgts);
    }

    static double[] nelderMead(double[]x0, List<ModelClasses.Pt>tgts, int maxIter){
        int dim=x0.length,nPts=tgts.size();
        double[][]S=new double[dim+1][dim]; S[0]=x0.clone();
        double initStep=SCALE_NORM*0.08;
        for(int i=1;i<=dim;i++){S[i]=x0.clone();S[i][i-1]+=(Math.abs(S[i][i-1])>1e-8?S[i][i-1]*0.12:initStep);}
        double[]f=new double[dim+1];
        for(int i=0;i<=dim;i++) f[i]=evalVec(S[i],tgts,nPts);
        for(int iter=0;iter<maxIter;iter++){
            Integer[]idx=new Integer[dim+1]; for(int i=0;i<=dim;i++) idx[i]=i;
            Arrays.sort(idx,(a,b)->Double.compare(f[a],f[b]));
            double[]xo=new double[dim];
            for(int i=0;i<dim;i++) for(int j=0;j<dim;j++) xo[j]+=S[idx[i]][j];
            for(int j=0;j<dim;j++) xo[j]/=dim;
            double[]worst=S[idx[dim]],xr=nmStep(xo,worst,1.0);
            double fr=evalVec(xr,tgts,nPts),fbest=f[idx[0]],fsec=f[idx[dim-1]];
            if(fr<fbest){
                double[]xe=nmStep(xo,worst,2.0);double fe=evalVec(xe,tgts,nPts);
                if(fe<fr){S[idx[dim]]=xe;f[idx[dim]]=fe;}else{S[idx[dim]]=xr;f[idx[dim]]=fr;}
            }else if(fr<fsec){S[idx[dim]]=xr;f[idx[dim]]=fr;}
            else{
                boolean out=fr<f[idx[dim]];
                double[]xc=out?nmStep(xo,worst,0.5):nmStepIn(xo,worst);
                double fc=evalVec(xc,tgts,nPts);
                if(fc<(out?fr:f[idx[dim]])){S[idx[dim]]=xc;f[idx[dim]]=fc;}
                else{double[]bst=S[idx[0]];for(int i=1;i<=dim;i++){for(int j=0;j<dim;j++)S[idx[i]][j]=bst[j]+0.5*(S[idx[i]][j]-bst[j]);f[idx[i]]=evalVec(S[idx[i]],tgts,nPts);}}
            }
            if(f[idx[0]]<1e-16) break;
        }
        int best=0;for(int i=1;i<=dim;i++) if(f[i]<f[best]) best=i;
        return S[best];
    }
    static double[]nmStep(double[]xo,double[]xw,double a){double[]r=new double[xo.length];for(int i=0;i<xo.length;i++)r[i]=xo[i]+a*(xo[i]-xw[i]);return r;}
    static double[]nmStepIn(double[]xo,double[]xw){double[]r=new double[xo.length];for(int i=0;i<xo.length;i++)r[i]=xo[i]-0.5*(xo[i]-xw[i]);return r;}

    static void applyDelta(ModelClasses.Mech m, int v, double d){
        switch(v){
            case 0->m.g=Math.max(MIN_LINK,m.g+d); case 1->m.a=Math.max(MIN_LINK,m.a+d);
            case 2->m.b=Math.max(MIN_LINK,m.b+d); case 3->m.c=Math.max(MIN_LINK,m.c+d);
            case 4->m.ux+=d; case 5->m.uy+=d; case 6->m.x0+=d; case 7->m.y0+=d;
            case 8->m.gamma=normalizeAngle(m.gamma+d);
            default->m.theta[v-BASE_DOF]+=d;
        }
    }

    static ModelClasses.Mech coordinateDescent(ModelClasses.Mech m, List<ModelClasses.Pt>tgts){
        ModelClasses.Mech best=m.copy();double bc=objective(best,tgts);
        for(double step:new double[]{1e-2,1e-3,1e-4}){
            boolean imp=true;
            for(int sw=0;sw<8&&imp;sw++){
                imp=false;int dims=BASE_DOF+best.theta.length;
                for(int vv=0;vv<dims;vv++) for(int dir=-1;dir<=1;dir+=2){
                    ModelClasses.Mech t=best.copy();applyDelta(t,vv,dir*step);normalizeTheta(t.theta);
                    double c=objective(t,tgts);if(c<bc-1e-18){bc=c;best=t;imp=true;}
                }
            }
        }
        return best;
    }

    static ModelClasses.Mech gradientDescent(ModelClasses.Mech m, List<ModelClasses.Pt>tgts){
        ModelClasses.Mech best=m.copy();double bc=objective(best,tgts);double lr=1e-3*SCALE_NORM;
        for(int iter=0;iter<120;iter++){
            double[]v=best.toVec(),grad=new double[v.length];
            double f0=evalVec(v,tgts,tgts.size()),h=1e-5*SCALE_NORM;
            for(int i=0;i<v.length;i++){
                double[]vp=v.clone();vp[i]+=h;double[]vm=v.clone();vm[i]-=h;
                grad[i]=(evalVec(vp,tgts,tgts.size())-evalVec(vm,tgts,tgts.size()))/(2*h);
            }
            double gn=0;for(double g:grad)gn+=g*g;gn=Math.sqrt(gn)+1e-14;
            double alpha=lr;
            for(int ls=0;ls<10;ls++){
                double[]vn=v.clone();for(int i=0;i<v.length;i++) vn[i]-=alpha*grad[i]/gn;
                double fn=evalVec(vn,tgts,tgts.size());
                if(fn<f0-1e-12){
                    ModelClasses.Mech mn=ModelClasses.Mech.fromVec(vn,tgts.size());
                    mn.g=Math.max(MIN_LINK,mn.g);mn.a=Math.max(MIN_LINK,mn.a);
                    mn.b=Math.max(MIN_LINK,mn.b);mn.c=Math.max(MIN_LINK,mn.c);
                    normalizeTheta(mn.theta);best=mn;bc=fn;break;
                }
                alpha*=0.5;
            }
            if(bc<1e-16) break;
        }
        return best;
    }

    static double[] solveLinear(double[][]A, double[]b){
        int n=b.length;double[][]M=new double[n][n+1];
        for(int i=0;i<n;i++){System.arraycopy(A[i],0,M[i],0,n);M[i][n]=b[i];}
        for(int col=0;col<n;col++){
            int piv=col;double ba=Math.abs(M[col][col]);
            for(int r=col+1;r<n;r++){double v=Math.abs(M[r][col]);if(v>ba){ba=v;piv=r;}}
            if(ba<1e-14) return null;
            if(piv!=col){double[]tmp=M[col];M[col]=M[piv];M[piv]=tmp;}
            double diag=M[col][col];for(int c=col;c<=n;c++) M[col][c]/=diag;
            for(int r=0;r<n;r++){if(r==col)continue;double fv=M[r][col];if(Math.abs(fv)<1e-20)continue;for(int c=col;c<=n;c++)M[r][c]-=fv*M[col][c];}
        }
        double[]x=new double[n];for(int i=0;i<n;i++) x[i]=M[i][n];return x;
    }

    static ModelClasses.Mech mechFromVec(double[]x, int nPts){
        double[]v=x.clone();
        v[0]=Math.max(MIN_LINK,v[0]);v[1]=Math.max(MIN_LINK,v[1]);
        v[2]=Math.max(MIN_LINK,v[2]);v[3]=Math.max(MIN_LINK,v[3]);
        v[8]=normalizeAngle(v[8]);
        double[]th=Arrays.copyOfRange(v,BASE_DOF,BASE_DOF+nPts);
        normalizeTheta(th);System.arraycopy(th,0,v,BASE_DOF,nPts);
        return ModelClasses.Mech.fromVec(v,nPts);
    }

    static double[][] analyticalJacobian(ModelClasses.Mech m, List<ModelClasses.Pt>tgts){
        int nPts=tgts.size(),rows=2*nPts,cols=BASE_DOF+nPts;
        double[][]J=new double[rows][cols];
        ModelClasses.Pose[]poses=solveTargetPoses(m); if(poses==null) return null;
        double cg=Math.cos(m.gamma),sg=Math.sin(m.gamma);
        for(int i=0;i<nPts;i++){
            ModelClasses.Pose p=poses[i];double th=m.theta[i],phi=p.phi,psi=p.psi;
            double cth=Math.cos(th),sth=Math.sin(th),cphi=Math.cos(phi),sphi=Math.sin(phi),cpsi=Math.cos(psi),spsi=Math.sin(psi);
            double ax=m.a*cth,ay=m.a*sth,plx=ax+m.ux*cphi-m.uy*sphi,ply=ay+m.ux*sphi+m.uy*cphi;
            double[]dPdphi={-m.ux*sphi-m.uy*cphi,m.ux*cphi-m.uy*sphi};
            double j11=-m.b*sphi,j12=m.c*spsi,j21=m.b*cphi,j22=-m.c*cpsi;
            double det=j11*j22-j12*j21; if(Math.abs(det)<1e-13) return null;
            for(int col=0;col<cols;col++){
                double dAx=0,dAy=0,dLx=0,dLy=0,dWx=0,dWy=0,df1=0,df2=0;
                boolean active=true;
                switch(col){
                    case 0->df1=-1;
                    case 1->{dAx=cth;dAy=sth;df1=cth;df2=sth;}
                    case 2->{df1=cphi;df2=sphi;}
                    case 3->{df1=-cpsi;df2=-spsi;}
                    case 4->{dLx=cphi;dLy=sphi;}
                    case 5->{dLx=-sphi;dLy=cphi;}
                    case 6->dWx=1;
                    case 7->dWy=1;
                    case 8->{dWx=-sg*plx-cg*ply;dWy=cg*plx-sg*ply;}
                    default->{int k=col-BASE_DOF;if(k==i){dAx=-m.a*sth;dAy=m.a*cth;df1=-m.a*sth;df2=m.a*cth;}else active=false;}
                }
                if(!active) continue;
                double dphi=((-df1)*j22-j12*(-df2))/det;
                dLx+=dAx+dPdphi[0]*dphi; dLy+=dAy+dPdphi[1]*dphi;
                dWx+=cg*dLx-sg*dLy; dWy+=sg*dLx+cg*dLy;
                J[2*i][col]=dWx/SCALE_NORM; J[2*i+1][col]=dWy/SCALE_NORM;
            }
        }
        return J;
    }

    static double[][] numericalJacobian(double[]x, List<ModelClasses.Pt>tgts, int nPts){
        ModelClasses.Mech base=mechFromVec(x,nPts);double[]br=posResiduals(base,tgts);if(br==null)return null;
        int mR=br.length,d=x.length;double[][]J=new double[mR][d];
        for(int j=0;j<d;j++){
            double h=1e-6*(1+Math.abs(x[j]));if(j>=BASE_DOF)h=1e-6;
            double[]xp=x.clone();xp[j]+=h;double[]xm=x.clone();xm[j]-=h;
            double[]rp=posResiduals(mechFromVec(xp,nPts),tgts);
            double[]rm=posResiduals(mechFromVec(xm,nPts),tgts);
            if(rp==null||rm==null) return null;
            double inv=1.0/(2*h);for(int i=0;i<mR;i++) J[i][j]=(rp[i]-rm[i])*inv;
        }
        return J;
    }

    static ModelClasses.Mech newtonRefine(ModelClasses.Mech seed, List<ModelClasses.Pt>tgts, int maxIter){
        int nPts=tgts.size(); ModelClasses.Mech best=sanitize(seed);
        double[]r=posResiduals(best,tgts); if(r==null) return best;
        double bc=ss(r); double lambda=1e-3;
        for(int iter=0;iter<maxIter;iter++){
            double[]x=best.toVec(); best=mechFromVec(x,nPts);
            r=posResiduals(best,tgts); if(r==null) break;
            double bcCur=ss(r);
            double rmseWorld=Math.sqrt(bcCur/nPts)*SCALE_NORM;
            if(rmseWorld<1e-12&&maxAbs(r)*SCALE_NORM<1e-11) break;
            double[][]J=analyticalJacobian(best,tgts);
            if(J==null) J=numericalJacobian(x,tgts,nPts); if(J==null) break;
            int mR=J.length,d=x.length;
            double[][]jtJ=new double[d][d];double[]jtR=new double[d];
            for(int i=0;i<mR;i++){double ri=r[i];for(int j=0;j<d;j++){double jij=J[i][j];jtR[j]+=jij*ri;for(int k=0;k<=j;k++)jtJ[j][k]+=jij*J[i][k];}}
            for(int j=0;j<d;j++){for(int k=0;k<j;k++)jtJ[k][j]=jtJ[j][k];jtJ[j][j]+=lambda;}
            double[]rhs=new double[d];for(int j=0;j<d;j++) rhs[j]=-jtR[j];
            double[]delta=solveLinear(jtJ,rhs);
            if(delta==null){lambda=Math.min(1e8,lambda*10);continue;}
            if(maxAbs(delta)<1e-12) break;
            boolean acc=false;double alpha=1.0;
            for(int ls=0;ls<14;ls++){
                double[]trial=x.clone();for(int j=0;j<trial.length;j++) trial[j]+=alpha*delta[j];
                ModelClasses.Mech tm=mechFromVec(trial,nPts); tm=fitCouplerLS(tm,tgts);
                double tc=posCost(tm,tgts);
                if(tc<bc){best=tm;bc=tc;r=posResiduals(best,tgts);lambda=Math.max(1e-12,lambda*0.35);acc=true;break;}
                alpha*=0.5;
            }
            if(!acc){lambda=Math.min(1e8,lambda*5);if(lambda>1e7)break;}
            else if(bc<1e-24||maxAbs(r)<1e-12) break;
        }
        return best;
    }

    static ModelClasses.Mech fitCouplerLS(ModelClasses.Mech m, List<ModelClasses.Pt>tgts){
        ModelClasses.Mech t=sanitize(m);
        ModelClasses.Pose[]poses=solveTargetPoses(t);if(poses==null)return t;
        double s11=0,s12=0,s22=0,b1=0,b2=0;
        for(int i=0;i<tgts.size();i++){
            ModelClasses.Pose p=poses[i];double alpha=t.gamma+p.phi,ca=Math.cos(alpha),sa=Math.sin(alpha);
            double bx=tgts.get(i).x()-p.A.x(),by=tgts.get(i).y()-p.A.y();
            s11+=ca*ca+sa*sa;s12+=ca*(-sa)+sa*ca;s22+=sa*sa+ca*ca;
            b1+=ca*bx+sa*by;b2+=(-sa)*bx+ca*by;
        }
        double det=s11*s22-s12*s12;if(Math.abs(det)<1e-12)return t;
        t.ux=(b1*s22-s12*b2)/det;t.uy=(s11*b2-s12*b1)/det;return t;
    }

    static List<ModelClasses.Pt> targetsInThetaOrder(List<ModelClasses.Pt> origPts, int[] perm){
        List<ModelClasses.Pt> o=new ArrayList<>(perm.length);
        for(int idx:perm) o.add(origPts.get(idx));
        return o;
    }

    static double rmseWorld(ModelClasses.Mech m, List<ModelClasses.Pt> targetsOrdered){
        double[]r=posResiduals(m,targetsOrdered);
        if(r==null) return Double.POSITIVE_INFINITY;
        return Math.sqrt(ss(r)/targetsOrdered.size())*SCALE_NORM;
    }

    static double maxPointError(ModelClasses.Mech m, List<ModelClasses.Pt>tgts){
        double[]r=posResiduals(m,tgts);if(r==null)return Double.POSITIVE_INFINITY;
        double max=0;
        for(int i=0;i<tgts.size();i++){double ex=r[2*i]*SCALE_NORM,ey=r[2*i+1]*SCALE_NORM;max=Math.max(max,Math.hypot(ex,ey));}
        return max;
    }

    static ModelClasses.Mech refineMechanism(ModelClasses.Mech seed,
                                              List<ModelClasses.Pt> targets,
                                              long rngSeed, boolean light){
        int n=targets.size();
        int saI=light?220:SA_ITERS_REFINE,nmI=light?220:NM_ITERS_REFINE;
        Random rng=new Random(rngSeed);
        ModelClasses.Mech cur=sanitize(fitCouplerLS(sanitize(seed),targets));
        double cc=objective(cur,targets);
        ModelClasses.Mech best=cur.copy(); double bc=cc;
        double tS=40,tE=1e-6,cool=Math.pow(tE/tS,1.0/saI),temp=tS;
        for(int it=0;it<saI;it++){
            ModelClasses.Mech nb=mutate(cur,rng,temp);
            if((it&31)==0) nb=fitCouplerLS(nb,targets);
            double nc=objective(nb,targets);
            if(nc<cc||rng.nextDouble()<Math.exp((cc-nc)/Math.max(1e-30,temp))){cur=nb;cc=nc;if(cc<bc){best=cur.copy();bc=cc;}}
            temp*=cool;
        }
        best=fitCouplerLS(sanitize(best),targets);
        bc=objective(best,targets);
        ModelClasses.Mech nm=sanitize(ModelClasses.Mech.fromVec(nelderMead(best.toVec(),targets,nmI),n));
        nm=fitCouplerLS(nm,targets);
        if(objective(nm,targets)<bc){best=nm;bc=objective(nm,targets);}
        ModelClasses.Mech gd=gradientDescent(best,targets);gd=fitCouplerLS(gd,targets);
        if(objective(gd,targets)<bc){best=gd;bc=objective(gd,targets);}
        ModelClasses.Mech cd=coordinateDescent(best,targets);cd=fitCouplerLS(cd,targets);
        if(objective(cd,targets)<bc){best=cd;bc=objective(cd,targets);}
        ModelClasses.Mech nr=newtonRefine(best,targets,light?160:200);
        nr=fitCouplerLS(nr,targets);
        if(posCost(nr,targets)<posCost(best,targets)) best=nr;
        best=fitCouplerLS(sanitize(best),targets);
        if(rmseWorld(best,targets)>1e-12){
            best=newtonRefine(best,targets,light?280:400);
            best=fitCouplerLS(best,targets);
        }
        if(!light){
            best=coordinateDescent(best,targets);
            best=fitCouplerLS(best,targets);
            best=newtonRefine(best,targets,350);
            best=fitCouplerLS(best,targets);
        }
        return sanitize(best);
    }

    static ModelClasses.Mech refineMechanism(ModelClasses.Mech seed,
                                              List<ModelClasses.Pt> targets, long rngSeed){
        return refineMechanism(seed,targets,rngSeed,false);
    }

    // ═══════════════════════════════════════════════════════════════════════
    //  BUILD SynthResult FROM SolverCandidate
    // ═══════════════════════════════════════════════════════════════════════

    static ModelClasses.SynthResult buildResult(ModelClasses.SolverCandidate sc,
                                                  List<ModelClasses.Pt> origPts,
                                                  int[] perm, long refineSeed) {
        ModelClasses.Mech m0=assembleMechFromCandidate(sc,origPts,perm);
        if(m0==null) return null;
        List<ModelClasses.Pt> ordered=targetsInThetaOrder(origPts,perm);
        ModelClasses.Mech m=null;
        double rmseOrd=Double.POSITIVE_INFINITY;
        for(int att=0;att<REFINE_SEED_TRIES;att++){
            ModelClasses.Mech tryM=refineMechanism(m0,ordered,refineSeed+503L*att);
            double rtry=rmseWorld(tryM,ordered);
            if(Double.isFinite(rtry)&&rtry<rmseOrd){m=tryM;rmseOrd=rtry;}
            if(rmseOrd<=REFINE_RMSE_TOL) break;
        }
        if(m==null||!Double.isFinite(rmseOrd)||rmseOrd>REFINE_RMSE_TOL){
            int nPt=ordered.size();
            int nRescue=(nPt>=5)?36:16;
            Random rgr=new Random(refineSeed+3333L);
            for(int rg=0;rg<nRescue;rg++){
                ModelClasses.Mech g=fitCouplerLS(sanitize(randomGuess(ordered,rgr)),ordered);
                ModelClasses.Mech tryR=refineMechanism(g,ordered,refineSeed+997L*rg+19L,true);
                double rt=rmseWorld(tryR,ordered);
                if(Double.isFinite(rt)&&(m==null||rt<rmseOrd)){m=tryR;rmseOrd=rt;}
                if(rmseOrd<=REFINE_RMSE_TOL) break;
            }
            if(m!=null&&Double.isFinite(rmseOrd)&&rmseOrd>REFINE_RMSE_TOL){
                m=refineMechanism(m,ordered,refineSeed+7771L,false);
                rmseOrd=rmseWorld(m,ordered);
            }
            if(m!=null&&Double.isFinite(rmseOrd)&&rmseOrd>REFINE_RMSE_TOL&&nPt>=5){
                Random rgr2=new Random(refineSeed+9091L);
                for(int rg=0;rg<14;rg++){
                    ModelClasses.Mech g=fitCouplerLS(sanitize(randomGuess(ordered,rgr2)),ordered);
                    ModelClasses.Mech tryR=refineMechanism(g,ordered,refineSeed+8191L*rg,true);
                    double rt=rmseWorld(tryR,ordered);
                    if(Double.isFinite(rt)&&rt<rmseOrd){m=tryR;rmseOrd=rt;}
                    if(rmseOrd<=REFINE_RMSE_TOL) break;
                }
                if(rmseOrd>REFINE_RMSE_TOL&&m!=null){
                    m=refineMechanism(m,ordered,refineSeed+12021L,false);
                    rmseOrd=rmseWorld(m,ordered);
                }
            }
        }
        if(m==null||!Double.isFinite(rmseOrd)||rmseOrd>REFINE_RMSE_TOL) return null;

        m.refA=m0.refA;m.refB=m0.refB;m.refC=m0.refC;
        ModelClasses.SynthResult r=new ModelClasses.SynthResult();r.mech=m;
        r.curve=generateCurve(m,1400);
        r.fitted=new ArrayList<>();
        int nP=origPts.size();
        r.maxErr=0;
        double errSq=0;
        ModelClasses.Pose[] poses=solveTargetPoses(m);
        if(poses==null) return null;
        for(int j=0;j<nP;j++){
            ModelClasses.Pt tgt=origPts.get(j);
            int k=-1;
            for(int t=0;t<perm.length;t++) if(perm[t]==j){k=t;break;}
            if(k<0) return null;
            ModelClasses.Pose p=poses[k];
            if(p==null||!p.ok) return null;
            r.fitted.add(p.P);
            double err=p.P.distTo(tgt);
            errSq+=err*err;
            r.maxErr=Math.max(r.maxErr,err);
        }
        r.rmse=Math.sqrt(errSq/nP);
        r.maxErr=Math.max(r.maxErr,maxPointError(m,ordered));
        return r;
    }

    // ═══════════════════════════════════════════════════════════════════════
    //  MASTER ENTRY: SYNTHESIZE ALL C(n,2) MECHANISMS
    // ═══════════════════════════════════════════════════════════════════════

    public static List<ModelClasses.SynthResult> synthesizeAll(List<ModelClasses.Pt> tgts){
        computeNorm(tgts);
        int n=tgts.size();
        List<ModelClasses.SynthResult>results=new ArrayList<>();
        int pairIdx=0;

        if(n==4){
            for(int i=0;i<4;i++){
                for(int j=i+1;j<4;j++){
                    int[]rem=new int[2];int ri=0;
                    for(int k=0;k<4;k++) if(k!=i&&k!=j) rem[ri++]=k;
                    int pi=i,pj=rem[0],pk=j,pl=rem[1];
                    ModelClasses.SolverCandidate sc=sweep4Point(tgts,pi,pj,pk,pl);
                    if(sc==null){
                        System.out.printf("  Pair P%d–P%d: no candidate%n",i+1,j+1);
                        continue;
                    }
                    int[]perm={pi,pj,pk,pl};
                    ModelClasses.SynthResult sr=buildResult(sc,tgts,perm,42L+137L*pairIdx++);
                    if(sr!=null){
                        sr.pairI=i;sr.pairJ=j;
                        System.out.printf("  Pair P%d–P%d: RMSE=%.6f%n",i+1,j+1,sr.rmse);
                        results.add(sr);
                    }else{
                        System.out.printf("  Pair P%d–P%d: refine RMSE > tol%n",i+1,j+1);
                    }
                }
            }
        }else if(n==5){
            for(int i=0;i<5;i++) for(int j=i+1;j<5;j++){
                int[]rem=new int[3];int ri=0;
                for(int k=0;k<5;k++) if(k!=i&&k!=j) rem[ri++]=k;
                int p2=rem[0],p3=rem[1],p4=rem[2];
                ModelClasses.SolverCandidate sc=sweep5Point(tgts,i,j,p2,p3,p4);
                if(sc==null){
                    System.out.printf("  Pair P%d–P%d: no candidate%n",i+1,j+1);
                    continue;
                }
                int[]perm5={i,p2,p3,p4,j};
                ModelClasses.SynthResult sr=buildResult(sc,tgts,perm5,42L+137L*pairIdx++);
                if(sr!=null){
                    sr.pairI=i;sr.pairJ=j;
                    System.out.printf("  Pair P%d–P%d: RMSE=%.6f%n",i+1,j+1,sr.rmse);
                    results.add(sr);
                }else{
                    System.out.printf("  Pair P%d–P%d: refine RMSE > tol%n",i+1,j+1);
                }
            }
        }

        results.sort(Comparator.comparingDouble(r->r.rmse));
        for(int k=0;k<results.size();k++){
            ModelClasses.SynthResult r=results.get(k);
            r.label=String.format("#%d P%d–P%d RMSE=%.5f",k+1,r.pairI+1,r.pairJ+1,r.rmse);
        }
        return results;
    }
}
