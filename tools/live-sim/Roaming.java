package frc.robot.kitbot;

import java.util.*;
import org.frcworldstate.core.Geometry.Vec2;
import org.frcworldstate.core.PlannerBackend.Obstacle;
import static frc.robot.kitbot.LiveSim.point;

/** Hidden trajectories shared by seed. Chassis are kinematic, and never steer toward
 * or away from either policy. Their bumpers can transfer momentum to loose pieces. */
final class Roaming extends Traffic {
    static final double R=CONTACT/2, MAX=2.85;
    private final Vec2[][] path=new Vec2[2][3301];
    Roaming(long seed,List<Obstacle> blocks){
        super(0,true);
        var rng=new Random(99173*seed+8741);
        Vec2[] p={point(6.24,1.2+5.6*rng.nextDouble()),point(10.28,1.2+5.6*rng.nextDouble())};
        Vec2[] v={Roller.ZERO,Roller.ZERO},goal=v.clone();
        int[] change={0,0};
        for(int k=0;k<path[0].length;k++){
            for(int i=0;i<2;i++){
                if(k>=change[i]){
                    goal[i]=FuelPlanner.unit(2*Math.PI*rng.nextDouble()).scale(rng.nextDouble()<.13?0:1.2+1.65*rng.nextDouble());
                    change[i]=k+32+rng.nextInt(87);
                }
                v[i]=v[i].add(limit(goal[i].subtract(v[i]),Crossings.ACCEL*LiveSim.DT));
                // Reflect at solid boundaries. Retry on the next tick from the last clear pose.
                var next=p[i].add(v[i].scale(LiveSim.DT));
                Vec2 normal=null;
                if(next.x()<R||next.x()>LiveSim.W-R)normal=point(1,0);
                if(next.y()<R||next.y()>LiveSim.H-R)normal=point(0,1);
                for(var b:blocks)if(next.subtract(b.centerM()).norm()<R+b.radiusM())normal=next.subtract(b.centerM());
                if(next.subtract(p[1-i]).norm()<CONTACT)normal=next.subtract(p[1-i]);
                if(normal==null)p[i]=next;
                else{
                    var n=normal.scale(1/normal.norm());
                    v[i]=v[i].subtract(n.scale(2*Roller.dot(n,v[i])));
                    goal[i]=v[i];change[i]=k+23;
                }
                path[i][k]=p[i];
            }
        }
    }
    static Vec2 limit(Vec2 v,double speed){return v.norm()<=speed?v:v.scale(speed/v.norm());}
    @Override boolean lanes(){return false;}
    @Override Vec2 at(int i,double time){
        double t=Math.min(path[i].length-2,Math.max(0,time/LiveSim.DT+20));
        int k=(int)t;
        return path[i][k].scale(1-(t-k)).add(path[i][k+1].scale(t-k));
    }
    @Override Slot schedule(pathplanning.motion.SwerveTrajectory r,double now,boolean canWait){
        throw new IllegalStateException("Future motion is private");
    }

    /** Same alpha-beta update as V2, independently on each axis. */
    static final class Estimate extends Crossings.Estimate {
        final Vec2[] p={Roller.ZERO,Roller.ZERO},v=p.clone();
        final double[] last={Double.NEGATIVE_INFINITY,Double.NEGATIVE_INFINITY},error={.08,.08};
        void accept(int i,Vec2 z,double time){
            double dt=time-last[i];
            if(dt<=0)return;
            if(dt>.35){p[i]=z;v[i]=Roller.ZERO;error[i]=.08;}
            else{
                var predicted=p[i].add(v[i].scale(dt));
                var innovation=z.subtract(predicted);
                error[i]=.75*error[i]+.25*innovation.norm();
                p[i]=predicted.add(innovation.scale(.76));
                v[i]=limit(v[i].add(innovation.scale(.27/dt)),3);
            }
            last[i]=time;
        }
        @Override double age(int i,double time){return time-last[i];}
        @Override Vec2 at(int i,double time){
            var q=p[i].add(v[i].scale(Math.min(1.65,Math.max(0,age(i,time)))));
            return point(Math.max(R,Math.min(LiveSim.W-R,q.x())),Math.max(R,Math.min(LiveSim.H-R,q.y())));
        }
        @Override boolean lanes(){return false;}
        double margin(int i,double time){
            double t=Math.min(.85,Math.max(0,age(i,time)));
            return Math.min(.46,error[i]+.15*t+.43*t*t);
        }
    }
}
