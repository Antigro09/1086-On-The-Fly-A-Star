package pathplanning.motion;

import java.util.List;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import pathplanning.geometric.Geometry.MapSnapshot;
import pathplanning.geometric.Geometry.Pose;
import pathplanning.motion.MotionPath.*;

/** Exact curve and time law form one immutable plan. A* supplies a corridor seed only. */
public record SwerveTrajectory(Curve curve, Profile profile, SwerveModel model, String continuity) {
    public double duration() { return profile.durationSec(); }
    public Sample sample(double seconds) { return TimeParameterizer.atTime(curve,profile,seconds); }

    public record State(Sample pose, double curvature, double ax, double ay, double alpha) {
        public double acceleration() { return Math.hypot(ax,ay); }
    }
    public SwerveModel.Module module(State state,int index) {
        Sample p=state.pose();
        return model.module(index,p.headingRadians(),p.vxMps(),p.vyMps(),p.omegaRadPerSec(),
                state.ax(),state.ay(),state.alpha());
    }
    /** Right continuous at switches, zero acceleration once stopped. */
    public State state(double seconds) {
        Sample p=sample(seconds);
        double curvature=0, alpha=0;
        if (!curve.segments().isEmpty()) {
            Bezier b=curve.segments().get(p.segment());
            Pose v=b.derivative(p.u()), a=b.secondDerivative(p.u());
            double norm=Math.hypot(v.x(),v.y());
            curvature=(v.x()*a.y()-v.y()*a.x())/(norm*norm*norm);
        }
        List<Sample> samples=profile.samples();
        int lo=0, hi=samples.size()-1;
        while (lo+1<hi) {
            int mid=(lo+hi)>>>1;
            if (samples.get(mid).timeSec()<=p.timeSec()) lo=mid; else hi=mid;
        }
        if (p.timeSec()<duration()) {
            Sample a=samples.get(lo), b=samples.get(hi);
            alpha=(b.omegaRadPerSec()-a.omegaRadPerSec())/(b.timeSec()-a.timeSec());
        }
        double nx= Math.cos(p.tangentRadians()), ny=Math.sin(p.tangentRadians());
        double normal=curvature*p.speedMps()*p.speedMps();
        return new State(p,curvature,nx*p.accelerationMps2()-ny*normal,ny*p.accelerationMps2()+nx*normal,alpha);
    }
    /** A hard stop (cancelled/deadline) never publishes an incomplete candidate.
     * Fast mode spends less effort comparing already-feasible spline shapes. */
    public static SwerveTrajectory generate(List<Pose> seed, MapSnapshot map, double radius,
            double vx,double vy,double omega,SwerveModel model,boolean fast,BooleanSupplier stop) {
        Candidate candidate=prepare(seed,map,radius,vx,vy,omega,model,fast,stop);
        return candidate==null?null:candidate.finish();
    }

    /** Only cost and length are available while ranking. A valid execution result
     * requires all the sample checks and a fresh deadline check in finish(). */
    public static final class Candidate {
        private final Curve curve;
        private final TimeParameterizer.Schedule schedule;
        private final SwerveModel model;
        private final String continuity;
        private final BooleanSupplier stop;
        private Candidate(Curve curve, TimeParameterizer.Schedule schedule, SwerveModel model,
                          String continuity, BooleanSupplier stop) {
            this.curve=curve;
            this.schedule=schedule;
            this.model=model;
            this.continuity=continuity;
            this.stop=stop;
        }
        public double duration() { return schedule.duration; }
        public double length() { return curve.lengthM(); }
        public SwerveTrajectory finish() {
            if(stop.getAsBoolean())return null;
            class Guard implements Runnable {
                int calls;
                public void run() {
                    if ((++calls&63)==0 && stop.getAsBoolean()) throw Deadline.INSTANCE;
                }
            }
            try {
                var profile=schedule.finish(new Guard());
                return stop.getAsBoolean()?null:new SwerveTrajectory(curve,profile,model,continuity);
            } catch (IllegalArgumentException | Deadline discarded) {
                return null;
            }
        }
    }

    public static Candidate prepare(List<Pose> seed, MapSnapshot map, double radius,
            double vx,double vy,double omega,SwerveModel model,boolean fast,BooleanSupplier stop) {
        Objects.requireNonNull(model);
        if (seed==null || seed.isEmpty() || seed.size()>128 || !Double.isFinite(vx)
                || !Double.isFinite(vy) || !Double.isFinite(omega)) return null;
        double speed=Math.hypot(vx,vy);
        if (speed>model.maxSpeed()+1e-12 || Math.abs(omega)>model.maxOmega()+1e-12) return null;
        // A field/robot rotation can add an ulp at an exact velocity cap.
        final double initialSpeed=Math.min(speed,model.maxSpeed());
        final double initialOmega=Math.copySign(Math.min(Math.abs(omega),model.maxOmega()),omega);
        double start=seed.get(0).headingRadians(), end=seed.get(seed.size()-1).headingRadians();
        Double tangent=speed==0 ? null : Math.atan2(vy,vx);
        Limits nominal=new Limits(model.maxSpeed(),model.maxAcceleration(),model.maxCentripetal(),
                model.maxOmega(),model.maxAlpha(),initialSpeed,0,start,end,initialOmega,0);
        class Search {
            int accepted;
            int polls;
            Candidate best;
            void check() { if (stop.getAsBoolean()) throw Deadline.INSTANCE; }
            void poll() { if ((++polls & 63)==0) check(); }
            void consider(Curve proposed,boolean spline,boolean integrated) {
                check();
                // No instantaneous direction changes, even if A*'s polygonal backup is feasible.
                for (Knot k:proposed.knots()) if (k.stop()) return;
                try {
                    Curve c=integrated ? proposed : TimeParameterizer.integratedCurve(proposed,this::poll);
                    var envelope=model.envelope(c.lengthM(),start,end,initialSpeed,initialOmega);
                    var schedule=TimeParameterizer.schedule(c,envelope.limits(),envelope.ramp(),this::poll);
                    check();
                    if (best==null || schedule.duration<best.duration()-1e-7) {
                        best=new Candidate(c,schedule,model,c.lengthM()==0 ? "TURN"
                                : spline ? "G2" : "C1",stop);
                    }
                    if (++accepted>=(fast ? 1 : 2) || c.segments().size()<=1) throw Enough.INSTANCE;
                } catch (IllegalArgumentException infeasible) {
                    // Try a different certified shape without changing the measured boundary speeds.
                }
            }
        }
        var search=new Search();
        try {
            search.check();
            Curve direct=BezierSmoother.direct(seed,map,radius,tangent,search::poll);
            if (direct!=null) search.consider(direct,true,false);
            SplineOptimizer.visitCandidates(seed,map,radius,tangent,nominal,search::poll,
                    c->search.consider(c,true,true),true);
            if (search.best==null)
                BezierSmoother.visitCandidates(seed,map,radius,tangent,search::poll,
                        c->search.consider(c,false,false));
        } catch (Enough complete) {
            // All accepted candidates have complete geometry and timing certificates.
        } catch (Deadline expired) {
            return null;
        }
        return stop.getAsBoolean() ? null : search.best;
    }
    private static final class Enough extends RuntimeException {
        private static final long serialVersionUID=1L;
        static final Enough INSTANCE=new Enough();
        private Enough(){ super(null,null,false,false); }
    }
    private static final class Deadline extends RuntimeException {
        private static final long serialVersionUID=1L;
        static final Deadline INSTANCE=new Deadline();
        private Deadline(){ super(null,null,false,false); }
    }
}
