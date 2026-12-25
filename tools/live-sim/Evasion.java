package frc.robot.kitbot;

import org.frcworldstate.core.Geometry.Vec2;
import static frc.robot.kitbot.LiveSim.*;

/** Shared 2D adaptation of V2's crossing check. V3 also evaluates lateral escape
 * when an approaching robot would sweep over the braking position. */
final class Evasion {
    private static final int[] BURSTS={6,12,18},FLEX={3,6,9,12,18};
    Vec2 steering;
    boolean adaptive;
    int dodges,reaims;
    private static final double A=model.maxAcceleration();
    private double gap(LiveSim s,Vec2 pos,double dt){
        var estimate=(Roaming.Estimate)s.traffic;
        double min=100;
        for(int i=0;i<estimate.size();i++){
            double margin=s.escape!=null&&s.escape.selective?Escape.reserve(estimate,i,s.elapsed,dt,pos):adaptive?estimate.margin(i,s.elapsed+dt):.13;
            min=Math.min(min,pos.subtract(estimate.at(i,s.elapsed+dt)).norm()-Traffic.CONTACT-estimate.padding(i)-margin);
        }
        return min;
    }
    void monitor(LiveSim s){
        boolean flexible=s.traffic.turnAware();
        boolean escaping=steering!=null;
        steering=null;
        if(s.stress.recovering()){
            if(s.escape==null||!s.escape.walls||s.stress.retreatClear(s))return;
            s.stress.cancelRetreat(s);
        }
        var start=s.pose().position();
        var v=point(s.vx,s.vy);
        double speed=v.norm(),stopTime=speed/A;
        double drive=100,stop=100,nearStop=100;
        boolean stale=s.stress.stale(s.elapsed);
        for(double dt=.04;dt<=Math.max(adaptive?1.02:.88,stopTime+.18);dt+=.06){
            var brake=start.add(v.scale(stopTime<1e-8?0:dt<stopTime?dt*(1-.5*dt/stopTime):.5*stopTime));
            double braked=gap(s,brake,dt);
            stop=Math.min(stop,braked);
            if(dt<=Math.max(.50,stopTime+.12))nearStop=Math.min(nearStop,braked);
            if(s.route==null)drive=stop;
            else{
                var q=s.route.sample(s.t+Math.max(0,dt-s.wait));
                drive=Math.min(drive,gap(s,point(q.x(),q.y()),dt));
            }
        }
        boolean moved=false;
        if(s.temporal()&&s.route!=null&&s.t>.24&&s.chosen>0&&s.t<s.route.duration()-.30){
            var track=s.stress.sensor.memory.get(s.chosen);
            if(track!=null && s.stress.sensor.age(s.chosen,s.elapsed)<.18){
                var end=s.route.sample(s.route.duration());
                var aim=s.goal.add(FuelPlanner.unit(end.headingRadians()).scale(s.standoff()));
                moved=track.at(s.elapsed+s.route.duration()-s.t).subtract(aim).norm()>.37;
            }
        }
        if(!escaping&&!stale&&!moved&&drive>=0)return;
        var map=s.map();
        var arena=s.arena(map);
        boolean room=FuelPlanner.clear(arena,start,start.add(v.scale(.5*stopTime)),map,1);
        // Prefer braking for marginal, distant conflicts. Re-evaluate
        // after every step and never wait for a second vote on imminent risk.
        boolean marginal=s.escape!=null&&s.escape.selective&&!escaping&&room
                &&stop>-.14&&nearStop>.08;
        if(adaptive&&!stale&&!marginal&&stop<0&&drive<0){
            boolean spaceAware=s.escape!=null&&s.escape.selective;
            double best=Math.max(stop,drive);
            if(spaceAware)best-=Escape.pocket(start.add(v.scale(.5*stopTime)),map);
            for(int k=0;k<16;k++)for(int burst:flexible?FLEX:BURSTS){
                var dir=FuelPlanner.unit(k*Math.PI/8);
                // Keep an executable full brake from the very next 20 ms pose.
                // A clear 1 s evasive arc alone is insufficient if sensing drops out.
                var step=Roaming.limit(v.add(dir.scale(A*DT)),Math.max(3.2,speed));
                var after=start.add(v.add(step).scale(.5*DT));
                var halt=after.add(step.scale(.5*step.norm()/A+.002));
                if(!FuelPlanner.clear(arena,start,after,map,1)||!FuelPlanner.clear(arena,after,halt,map,1))continue;
                var p=start;
                var vel=v;
                double min=100,space=0;
                for(int j=1;j<=18;j++){
                    var u=j<=burst?Roaming.limit(vel.add(dir.scale(A*.06)),Math.max(3.2,speed))
                        :Roaming.limit(vel,Math.max(0,vel.norm()-A*.06));
                    var q=p.add(vel.add(u).scale(.03));
                    if(!FuelPlanner.clear(arena,p,q,map,1)){min=-100;break;}
                    double margin=gap(s,q,j*.06);
                    min=Math.min(min,margin);
                    // The first few steps can share the same tightest clearance.
                    // Use the following space to pick a way out of that pinch.
                    if(flexible)space+=Math.max(-1,Math.min(1,margin))*.009;
                    if(min+(flexible?.162:0)<=best)break;
                    p=q;vel=u;
                }
                if(flexible)min+=space;
                var destination=p.add(vel.scale(.5*vel.norm()/A));
                if(spaceAware)min-=Escape.pocket(destination,map);
                if(min>best&&FuelPlanner.clear(arena,p,destination,map,1)){
                    best=min;steering=step;
                }
            }
            if(steering!=null){
                if(!escaping)dodges++;
                s.edit();s.dirty=false;s.braking=true;s.chosen=-1;s.status="Evade crossing";
                return;
            }
        }
        if(s.route==null||!room||(!stale&&!moved&&stop<drive))return;
        if(moved)reaims++;
        if(s.moving())s.stress.brakes++;
        else s.holds++;
        s.edit();s.chosen=-1;s.dirty=false;s.braking=s.moving();
        s.status=stale?"Reacquire traffic":moved?"Reacquire ball":"Yield to traffic";
    }
}
