package frc.robot.kitbot;

import java.util.function.ObjDoubleConsumer;
import org.frcworldstate.core.Geometry.Vec2;

/** All controller-facing estimates come from delayed frames. The referee owns the real scene. */
final class Stress {
    final Observations sensor;
    final Roller roller=new Roller();
    final Traffic truth;
    final boolean reactive,free;
    final Evasion avoid;
    int brakes,rechecks,recoveries,retreatTick;
    private Vec2 retreat;
    private static final int STEPS=24;
    Stress(LiveSim s,boolean reactive){
        this(s,reactive,false,false);
    }
    Stress(LiveSim s,boolean reactive,boolean free,boolean temporal){
        this(s,reactive,free,temporal,false,false);
    }
    Stress(LiveSim s,boolean reactive,boolean free,boolean temporal,boolean tracking,boolean turns){
        this.reactive=reactive;this.free=free;
        truth=free?new Roaming(s.seed,s.map()):new Crossings(s.seed);
        sensor=new Observations(s.seed,free,temporal,tracking,turns);
        avoid=free?new Evasion():null;
        if(free)avoid.adaptive=temporal;
        if(free)roller.startFree(s.seed,truth,s.intake);
        for(int t=-18;t<=0;t++)sensor.update(t,s.intake,truth,s.pose().position());
        s.traffic=sensor.robots;
    }
    boolean stale(double now){
        for(int i=0;i<2;i++)if(sensor.robots.age(i,now)>.40)return true;
        return false;
    }
    static void metrics(LiveSim s,String prefix,ObjDoubleConsumer<String> out){
        if(s.stress==null)return;
        var stress=s.stress;
        var camera=stress.sensor;
        out.accept(prefix+"Recoveries",stress.recoveries);
        out.accept(prefix+"BrakeCount",stress.brakes);
        out.accept(prefix+"Stopped",s.guardStops);
        out.accept(prefix+"FrameMisses",camera.lastFrameMisses);
        out.accept(prefix+"LostFrames",camera.lostFrames);
        out.accept(prefix+"DetectionsMissed",camera.missed);
        out.accept(prefix+"Tracked",camera.tracks.balls.size());
        out.accept(prefix+"Physical",s.intake.balls.size());
        out.accept(prefix+"Deflections",stress.roller.rejected);
        out.accept(prefix+"Busy",stress.roller.crowded);
        out.accept(prefix+"CrossingAgeMs",1000*Math.min(10,Math.max(camera.robots.age(0,s.elapsed),camera.robots.age(1,s.elapsed))));
        out.accept(prefix+"Braking",s.braking?1:0);
    }
    static boolean canResume(LiveSim s,Vec2 end){
        // The planner requests 4 cm more than the emergency referee. Keep another
        // 2 mm for the final partial braking interval and check the walls too.
        var map=s.map();
        var arena=s.arena(map);
        double reserve=FuelPlanner.options(arena).clearanceM()-arena.clearance()+.002;
        double pad=arena.margin()+reserve;
        return end.x()>=pad && end.x()<=LiveSim.W-pad && end.y()>=pad && end.y()<=LiveSim.H-pad
                && FuelPlanner.clear(arena,s.pose().position(),end,map,1)
                && FuelPlanner.clear(arena,end,end,map,1,reserve);
    }
    // A valid emergency stop can lie inside A*'s extra padding. Never skip braking
    // for that reason. From rest, step out of the padding on a checked short line.
    void resume(LiveSim s){
        if(canResume(s,s.pose().position()))return;
        double best=Double.NEGATIVE_INFINITY;
        for(int k=0;k<16;k++){
            Vec2 delta=FuelPlanner.unit(k*Math.PI/8).scale(.09);
            Vec2 end=s.pose().position().add(delta);
            if(!canResume(s,end))continue;
            double clearance=Double.POSITIVE_INFINITY;
            if(free){
                for(int j=0;j<2;j++)for(double t=0;t<=.5;t+=.05)
                    clearance=Math.min(clearance,s.traffic.at(j,s.elapsed+t).subtract(end).norm());
            }else for(double lane:Traffic.LANES){
                clearance=Math.min(clearance,Math.abs(end.x()-lane));
                clearance=Math.min(clearance,Math.abs(s.x-lane));
            }
            if(clearance>Traffic.CONTACT+.04 && clearance>best){best=clearance;retreat=delta;}
        }
        if(retreat!=null){
            s.status="Clear planner margin";s.dirty=false;retreatTick=0;recoveries++;
        }
    }
    boolean recovering(){return retreat!=null;}
    void retreatStep(LiveSim s){
        // Symmetric 0.48 s triangular velocity. Its trapezoidal integral is exactly 9 cm.
        int step=++retreatTick;
        double rate=4.*Math.min(step,STEPS-step)/(STEPS*STEPS*LiveSim.DT);
        s.vx=retreat.x()*rate;s.vy=retreat.y()*rate;
        if(step==STEPS){retreat=null;s.dirty=true;}
    }
    void monitor(LiveSim s){
        if(free){avoid.monitor(s);return;}
        if(!reactive||s.route==null||s.wait>.001)return;
        // Re-evaluate a pending crossing after fresh observations. Brake only if stopping
        // outside its lane is possible. Stopping in the lane can make the conflict worse.
        double speed=Math.hypot(s.vx,s.vy);
        double stopTime=speed/LiveSim.model.maxAcceleration();
        double stopX=s.x+s.vx*stopTime*.5;
        for(double lane:Traffic.LANES)if(Math.abs(stopX-lane)<Traffic.CONTACT+.06)return;
        for(int j=0;j<2;j++){
            double lane=Traffic.LANES[j];
            double margin=Math.abs(stopX-lane)-Traffic.CONTACT;
            if(margin>.40||s.vx*(lane-s.x)<0||(stopX-lane)*(s.x-lane)<=0)continue;
            double age=sensor.robots.age(j,s.elapsed);
            for(double dt=.02;dt<=1.32;dt+=.04){
                var p=s.route.sample(s.t+dt);
                if(Math.abs(p.x()-lane)>Traffic.CONTACT+.08)continue;
                double span=dt+Math.max(0,age-.06);
                double lo=sensor.robots.extreme(j,s.elapsed,span,-1);
                double hi=sensor.robots.extreme(j,s.elapsed,span,1);
                double gap=Math.hypot(p.x()-lane,p.y()-Math.max(lo,Math.min(hi,p.y())));
                if(age<=.4 && gap>=Traffic.CONTACT+.08)continue;
                var end=new Vec2(stopX,s.y+s.vy*stopTime*.5);
                var map=s.map();
                if(!FuelPlanner.clear(s.arena(map),s.pose().position(),end,map,1))continue;
                if(speed>.001||Math.abs(s.omega)>.001){
                    brakes++;
                    s.edit();s.dirty=false;s.braking=true;s.status="Brake for traffic";s.chosen=-1;
                }else{
                    if(++rechecks%2==0){s.edit();return;}
                    s.wait=.18;s.holds++;
                    s.status="Recheck crossing";
                }
                return;
            }
        }
    }
}
