package frc.robot.kitbot;

import java.util.*;
import org.frcworldstate.core.Geometry.*;
import org.frcworldstate.core.PlannerBackend.Obstacle;

/** Synthetic front roller. A decision is never itself a pickup. */
final class Pickup {
    static final double STANDOFF=.49;
    final LinkedHashMap<Integer,Vec2> balls=new LinkedHashMap<>();
    int serial, collected;
    List<Vec2> flash=List.of();
    double flashUntil;
    int add(Vec2 p){balls.put(++serial,p);return serial;}
    void reset(){
        serial=collected=0;balls.clear();flash=List.of();flashUntil=0;
    }

    // Seeded stations on both sides and between traffic lanes. Avoid permanent parking
    // on a crossing. The robot still needs to drive through both crossings.
    void layout(long seed,Arena arena){
        reset();
        var rng=new Random(seed);
        for(int group=0;group<6;group++){
            int count=group%2==0?1:3+rng.nextInt(4);
            int zone=group%3;
            for(int attempt=0;attempt<500;attempt++){
                double x=switch(zone){
                    case 0 -> 1.8+rng.nextDouble()*2.1;
                    case 1 -> 8.06+rng.nextDouble()*.20;
                    default -> 12.65+rng.nextDouble()*2.65;
                };
                double y=zone==1?(group==1?1.50:3.38)+rng.nextDouble()*.24:1.48+rng.nextDouble()*5.25;
                var patch=new ArrayList<Vec2>();
                for(int j=0;j<count;j++){
                    var p=new Vec2(x+(j%2)*.205,y+(j/2-1)*.205);
                    if(p.subtract(new Vec2(1.6,3.5)).norm()<1.3
                            ||balls.values().stream().anyMatch(q->q.subtract(p).norm()<.95)
                            ||!FuelPlanner.clear(arena,p,p,arena.fixed(),1,.58))break;
                    patch.add(p);
                }
                if(patch.size()==count){patch.forEach(this::add);break;}
                if(attempt==499)throw new IllegalStateException("layout failed for seed "+seed);
            }
        }
    }
    void sweep(Pose2 from,Pose2 to,List<Obstacle> blocks,double now){
        // Sample at <= 2 cm of translation or <= .03 radians of rotation.
        int n=Math.max(1,(int)Math.ceil(Math.max(to.position().subtract(from.position()).norm()/.02,
                Math.abs(org.frcworldstate.core.Geometry.angle(to.headingRad()-from.headingRad()))/.03)));
        var taken=new ArrayList<Vec2>();
        var iter=balls.entrySet().iterator();
        while(iter.hasNext()){
            var entry=iter.next();
            var p=entry.getValue();
            if(p.subtract(to.position()).norm()>.95)continue;
            for(int k=0;k<=n;k++){
                var pose=from.interpolate(to,(double)k/n);
                var local=pose.toRobot(p);
                if(local.x()>=.35 && local.x()<=.59 && Math.abs(local.y())<=.345
                        && FuelPlanner.visible(pose.position(),new FuelPlanner.Target(entry.getKey(),p,1,.025),blocks)){
                    iter.remove();taken.add(p);collected++;break;
                }
            }
        }
        if(!taken.isEmpty()){flash=taken;flashUntil=now+.35;}
    }
}
