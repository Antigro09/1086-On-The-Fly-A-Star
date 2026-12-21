package frc.robot.kitbot;

import java.util.*;
import org.frcworldstate.core.Geometry.*;
import org.frcworldstate.core.PlannerBackend.Obstacle;

/** Planar, compliant roller approximation. SI. These coefficients need intake bench data. */
final class Roller {
    static final double R=.075, FACE=.4055+R, MOUTH=.575, WIDTH=.326;
    static final double DRAG=2.2, RESTITUTION=.36, STEP=LiveSim.DT/3;
    static final Vec2 ZERO=new Vec2(0,0);
    final Map<Integer,Vec2> velocity=new HashMap<>();
    final Map<Integer,Double> travel=new HashMap<>();
    final double[] ready=new double[3];
    int rejected,crowded,contacts,pushes;
    Traffic opponents;
    void startFree(long seed,Traffic truth,Pickup field){
        opponents=truth;
        var rng=new Random(seed^0x114def7L);
        // A few loose pieces already in motion at the start of the exercise.
        for(int id:field.balls.keySet())if(id==1||rng.nextDouble()<.18)
            velocity.put(id,FuelPlanner.unit(rng.nextDouble()*Math.PI*2).scale(.8+rng.nextDouble()*1.8));
    }
    private final Set<Integer> bouncing=new HashSet<>();

    void step(Pickup field,Pose2 from,Pose2 to,List<Obstacle> blocks,double now,Observations sensor){
        var taken=new ArrayList<Vec2>();
        Vec2 drive=to.position().subtract(from.position()).scale(1/LiveSim.DT);
        double turn=org.frcworldstate.core.Geometry.angle(to.headingRad()-from.headingRad())/LiveSim.DT;
        for(int k=1;k<=3;k++){
            var robot=from.interpolate(to,k/3.);
            double time=now-(3-k)*STEP;
            var it=field.balls.entrySet().iterator();
            while(it.hasNext()){
                var entry=it.next();
                int id=entry.getKey();
                Vec2 v=velocity.getOrDefault(id,ZERO),p=entry.getValue();
                if(v.norm()>0){
                    p=p.add(v.scale(STEP));
                    v=v.scale(Math.max(0,1-DRAG*STEP/v.norm()));
                }
                if(opponents!=null)for(int i=0;i<opponents.size();i++){
                    var center=opponents.at(i,time);
                    var d=p.subtract(center);
                    double dist=d.norm(),radius=.4055+R;
                    if(dist>=radius)continue;
                    var n=dist<1e-9?new Vec2(1,0):d.scale(1/dist);
                    var ov=center.subtract(opponents.at(i,time-STEP)).scale(1/STEP);
                    double impact=dot(ov.subtract(v),n);
                    p=center.add(n.scale(radius+.0001));
                    if(impact>0){
                        if(impact>.35)pushes++;
                        v=v.add(n.scale(1.13*impact));
                        travel.remove(id);
                    }
                }
                if(p.subtract(robot.position()).norm()<.85){
                    var d=robot.toRobot(p);
                    var relative=drive.subtract(v).rotate(-robot.headingRad()).add(new Vec2(-turn*d.y(),turn*d.x()));
                    double side=Math.abs(d.y());
                    boolean mouth=d.x()>=FACE-.05&&d.x()<=MOUTH&&side<WIDTH;
                    int lane=(int)Math.max(0,Math.min(2,Math.floor((d.y()+WIDTH)*3/(2*WIDTH))));
                    boolean busy=ready[lane]>time;
                    if(mouth&& !busy && relative.x()>-.5){
                        if(!travel.containsKey(id))contacts++;
                        // Side slip and edge contact reduce traction. At high closing speed a
                        // ball can run out of contact length before it is drawn in.
                        double grip=Math.max(.12,1-.58*Math.pow(side/WIDTH,4)-.21*Math.abs(relative.y()));
                        double draw=travel.getOrDefault(id,0.)+STEP*3.1*grip;
                        if(draw>=.125){
                            ready[lane]=time+.094;
                            it.remove();field.collected++;taken.add(p);sensor.confirm(id);
                            velocity.remove(id);travel.remove(id);bouncing.remove(id);continue;
                        }
                        travel.put(id,draw);
                    }else travel.remove(id);
                    if(Math.abs(d.x())<FACE && side<FACE && !(mouth&&!busy&&d.x()>=FACE-.03&&travel.containsKey(id))){
                        boolean fore=Math.abs(d.x())>=side;
                        var normal=fore?new Vec2(Math.copySign(1,d.x()),0):new Vec2(0,Math.copySign(1,d.y()));
                        double penetration=FACE-(fore?Math.abs(d.x()):side);
                        p=p.add(normal.rotate(robot.headingRad()).scale(penetration+.0001));
                        double closing=dot(normal,relative);
                        if(closing>0){
                            v=v.add(normal.rotate(robot.headingRad()).scale(1.13*closing));
                            if(bouncing.add(id)){rejected++;if(mouth&&busy)crowded++;}
                        }
                        travel.remove(id);
                    }else if(!mouth)bouncing.remove(id);
                }else {travel.remove(id);bouncing.remove(id);}
                entry.setValue(p);velocity.put(id,v);
            }
            collide(field,blocks);
        }
        if(!taken.isEmpty()){field.flash=taken;field.flashUntil=now+.35;}
    }

    static double dot(Vec2 a,Vec2 b){return a.x()*b.x()+a.y()*b.y();}
    static Vec2 reflect(Vec2 v,Vec2 n){
        return v.subtract(n.scale((1+RESTITUTION)*Math.min(0,dot(v,n))));
    }
    // Equal-mass discs exchange normal momentum. Solve wall and post penetrations last.
    void collide(Pickup field,List<Obstacle> blocks){
        var ids=field.balls.keySet().toArray(Integer[]::new);
        for(int i=0;i<ids.length;i++){
            int a=ids[i];
            Vec2 p=field.balls.get(a),v=velocity.get(a);
            for(int j=i+1;j<ids.length;j++){
                int b=ids[j];Vec2 q=field.balls.get(b);
                if(Math.abs(p.x()-q.x())>=2*R||Math.abs(p.y()-q.y())>=2*R)continue;
                var d=p.subtract(q);
                double gap=d.norm();
                if(gap>=2*R)continue;
                Vec2 n=gap<1e-9?new Vec2(1,0):d.scale(1/gap);
                var push=n.scale(R-gap/2);
                p=p.add(push);field.balls.put(b,q.subtract(push));
                var u=velocity.get(b);
                double impulse=(1+RESTITUTION)*Math.min(0,dot(v.subtract(u),n))/2;
                v=v.subtract(n.scale(impulse));velocity.put(b,u.add(n.scale(impulse)));
            }
            for(var o:blocks){
                var d=p.subtract(o.centerM());
                if(d.norm()<o.radiusM()+R){
                    var n=d.norm()<1e-9?new Vec2(1,0):d.scale(1/d.norm());
                    p=o.centerM().add(n.scale(o.radiusM()+R));v=reflect(v,n);
                }
            }
            double x=Math.max(R,Math.min(LiveSim.W-R,p.x())),y=Math.max(R,Math.min(LiveSim.H-R,p.y()));
            if(x!=p.x())v=reflect(v,new Vec2(Math.signum(x-p.x()),0));
            if(y!=p.y())v=reflect(v,new Vec2(0,Math.signum(y-p.y())));
            field.balls.put(a,new Vec2(x,y));velocity.put(a,v);
        }
    }
}
