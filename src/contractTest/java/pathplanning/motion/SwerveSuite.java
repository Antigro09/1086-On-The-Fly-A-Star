package pathplanning.motion;

import java.util.Arrays;
import java.util.List;
import java.util.Random;
import pathplanning.geometric.Geometry.*;
import pathplanning.motion.SwerveModel.Gains;

public final class SwerveSuite {
    static void check(boolean value,String message) {
        if (!value) throw new AssertionError(message);
    }
    static void near(double a,double b) { check(Math.abs(a-b)<2e-6,a+" != "+b); }
    static int tested;
    static void validate(SwerveTrajectory t,MapSnapshot map) {
        check(t!=null,"expected feasible curve");
        check(BezierSmoother.revalidate(t.curve(),map,.70,()->{}),"swept footprint");
        for (var k:t.curve().knots()) check(!k.stop(),"unrounded corner");
        for (var s:t.profile().samples()) verify(t,s.timeSec());
        for (int i=0;i<=500;i++) verify(t,t.duration()*i/500);
        var end=t.state(t.duration());
        near(0,end.pose().speedMps()); near(0,end.pose().omegaRadPerSec());
        near(0,end.acceleration()); near(0,end.alpha());
    }
    static void verify(SwerveTrajectory t,double time) {
        tested++;
        var s=t.state(time);
        var p=s.pose();
        var m=t.model();
        check(p.speedMps()<=m.maxSpeed()+1e-6,"speed");
        check(s.acceleration()<=m.maxAcceleration()+1e-5,"total acceleration "+s);
        check(Math.abs(p.omegaRadPerSec())<=m.maxOmega()+1e-6,"omega");
        check(Math.abs(s.alpha())<=m.maxAlpha()+1e-5,"alpha "+s);
        check(p.speedMps()*p.speedMps()*Math.abs(s.curvature())<=m.maxCentripetal()+1e-5,"centripetal");
        double fx=0,fy=0,tau=0;
        for (int i=0;i<4;i++) {
            var v=t.module(s,i);
            check(v.speed()<=m.wheelSpeed()+1e-5 && v.amps()<=m.statorAmps()+1e-5 &&
                    v.force()<=m.friction()*m.mass()*9.80665/4+1e-5 && v.volts()<=m.voltage()+1e-5,
                    "wheel exceeds limit "+i+" "+v+" "+s);
            fx+=v.fx(); fy+=v.fy();
            double x=i<2?m.wheelbase()/2:-m.wheelbase()/2,y=i%2==0?m.track()/2:-m.track()/2;
            double c=Math.cos(p.headingRadians()),d=Math.sin(p.headingRadians());
            tau+=(x*c-y*d)*v.fy()-(x*d+y*c)*v.fx();
        }
        near(m.mass()*s.ax(),fx); near(m.mass()*s.ay(),fy); near(m.inertia()*s.alpha(),tau);
    }
    static SwerveModel model(double amps,double volts,double grip,double mass,double moi) {
        return new SwerveModel(6.5,14,8,9,15,mass,moi,.53,.62,.0444754,4.66666667,5.79,
                amps,volts,grip,new Gains(4.75,0,0),new Gains(6,0,1));
    }
    public static void main(String[] args) {
        var robot=SwerveModel.rebuilt();
        var empty=new MapSnapshot(16,8,.1,160,80,new boolean[12800],List.of());
        var obstacle=new MapSnapshot(16,8,.1,160,80,new boolean[12800],
                List.of(new Envelope("post",new Rectangle(6.1,2.9,7.9,5.1),0)));
        var line=List.of(new Pose(1,4,0),new Pose(15,4,0));
        var bend=List.of(new Pose(1,4,0),new Pose(5.8,6,0),new Pose(8.2,6,0),new Pose(15,4,2.7));
        var turn=List.of(new Pose(2,2,3.1),new Pose(2,2,-3.1));
        var straight=SwerveTrajectory.generate(line,empty,.7,0,0,0,robot,false,()->false);
        validate(straight,empty);
        near(14/4.75+4.75/4.2,straight.duration());
        var s=SwerveTrajectory.generate(bend,obstacle,.7,0,0,0,robot,false,()->false);
        validate(s,obstacle);
        check(s.continuity().equals("G2"),"expected smooth global fit");
        var expired=new java.util.concurrent.atomic.AtomicBoolean();
        var candidate=SwerveTrajectory.prepare(bend,obstacle,.7,0,0,0,robot,false,expired::get);
        check(candidate!=null && candidate.duration()==s.duration() && candidate.length()==s.curve().lengthM(),
                "deferred route ranking changed the timing law");
        check(s.equals(candidate.finish()),"deferred route changed the checked sample sequence");
        expired.set(true);
        check(candidate.finish()==null,"obsolete candidate became executable");
        var untilStop=new java.util.concurrent.atomic.AtomicInteger(Integer.MAX_VALUE);
        var interrupted=SwerveTrajectory.prepare(bend,obstacle,.7,0,0,0,robot,false,
                ()->untilStop.decrementAndGet()<=0);
        untilStop.set(2);
        check(interrupted!=null && interrupted.finish()==null,"deadline during sample generation");
        var spin=SwerveTrajectory.generate(turn,empty,.7,0,0,0,robot,false,()->false);
        validate(spin,empty); check(spin.duration()<.4,"short way round");
        var moving=SwerveTrajectory.generate(bend,obstacle,.7,.2,.1,-.3,robot,false,()->false);
        validate(moving,obstacle);
        near(moving.sample(0).vxMps(),.2); near(moving.sample(0).vyMps(),.1); near(moving.sample(0).omegaRadPerSec(),-.3);
        check(SwerveTrajectory.generate(line,obstacle,.7,0,0,0,robot,false,()->false)==null,"cannot smooth through post");
        check(SwerveTrajectory.generate(bend,obstacle,.7,0,0,0,robot,false,()->true)==null,"cancelled");
        check(SwerveTrajectory.generate(line,empty,.7,7,0,0,robot,false,()->false)==null,"infeasible initial speed");
        double base=0;
        for (var m:List.of(model(75,12,1.2,52,4),model(14,12,1.2,52,4),model(75,7,1.2,52,4),
                model(75,12,.3,52,4),model(75,12,1.2,98,4))) {
            var a=SwerveTrajectory.generate(line,empty,.7,0,0,0,m,false,()->false);
            validate(a,empty);
            if (base>0) check(a.duration()>base+.05,"physical limit changes ETA "+m);
            else base=a.duration();
        }
        var rng=new Random(1086);
        for (int i=0;i<60;i++) {
            var m=model(12+rng.nextDouble()*90,7+rng.nextDouble()*5,.25+rng.nextDouble()*1.1,
                       28+rng.nextDouble()*42,2+rng.nextDouble()*8);
            validate(SwerveTrajectory.generate(bend,obstacle,.7,0,0,0,m,i%2==0,()->false),obstacle);
        }
        var f=new SwerveFollower(robot);
        var cmd=f.calculate(spin.sample(0),2,2,-3.1,0,0,0,.02);
        check(cmd.omega()<0 && Math.abs(cmd.omega())<=.02*robot.maxAlpha()+1e-6,"wrap and slew");
        var correction=f.calculate(straight.sample(0),.99,4,0,0,0,0,.02);
        near(correction.vx(),robot.translation().p()*.01);
        long[] timings=new long[120];
        for (int i=-20;i<timings.length;i++) {
            long t=System.nanoTime();
            check(SwerveTrajectory.generate(bend,obstacle,.7,0,0,0,robot,true,()->false)!=null,"bounded repeat");
            if (i>=0) timings[i]=(System.nanoTime()-t)/1000;
        }
        Arrays.sort(timings);
        System.out.printf("PASS %d states, 4 modules, bend %.3f s, post-A* fast fit median %d / p95 %d us (desktop)%n",
                tested,s.duration(),timings[60],timings[113]);
    }
}
