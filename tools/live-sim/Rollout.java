package frc.robot.kitbot;

import java.util.*;
import org.frcworldstate.core.Geometry.*;
import org.frcworldstate.core.PlannerBackend.Obstacle;
import pathplanning.motion.SwerveTrajectory;

/** Receding-horizon simulation policy. Speculation never advances either live world. */
final class Rollout {
    static final double DISCOUNT=.55, OVERHEAD=.18;
    record Target(int id, Pose2 goal, int patch, double priority) {}
    record Leg(int id, Pose2 goal, SwerveTrajectory route, Approach forecast, boolean detour){
        double seconds(){return forecast.delay+forecast.duration;}
        double chance(int ball){return forecast.probabilities.getOrDefault(ball,0.);}
    }
    record Future(Leg first,Leg second,double extra,double score,Escape.Check escape){
        double rawRate(){
            double time=first.seconds()+OVERHEAD+(second==null?0:DISCOUNT*(second.seconds()+OVERHEAD));
            return (first.forecast.estimate+DISCOUNT*extra)/time;
        }
    }
    record Decision(int incumbent,List<Future> futures){
        Future best(){return futures.get(0);}
    }
    private final LiveSim live;
    private final List<Obstacle> map;
    private final long start;
    private boolean timeLeft(){return System.nanoTime()-start<LiveSim.budget*9/10;}
    Rollout(LiveSim live,List<Obstacle> map,long start){
        this.live=live;this.map=map;this.start=start;
    }

    // Shortlist by rough swept width and distance. Keep distinct patches before
    // spending any spare search slots on different anchors inside the same patch.
    List<Target> targets(Pose2 from,Leg previous){
        var all=new ArrayList<Target>();
        for(var e:live.observed().balls.entrySet()){
            int id=e.getKey();
            if(previous!=null && previous.chance(id)>=.5)continue;
            double ahead=(previous==null?0:previous.seconds())+Math.sqrt(e.getValue().subtract(from.position()).norm());
            Vec2 ball=live.predict(id,ahead),delta=ball.subtract(from.position());
            if(delta.norm()<Pickup.STANDOFF-.06)continue;
            double yaw=FuelPlanner.heading(delta);
            var dest=new Pose2(ball.subtract(FuelPlanner.unit(yaw).scale(Pickup.STANDOFF)),yaw);
            if(!FuelPlanner.clear(live.arena(map),dest.position(),dest.position(),map,1) ||
                    !FuelPlanner.visible(dest.position(),new FuelPlanner.Target(id,ball,1,.025),map))continue;
            double sweep=0;
            int patch=0;
            for(var p:live.observed().balls.entrySet()){
                var d=live.predict(p.getKey(),ahead).subtract(ball).rotate(-yaw);
                if(Math.abs(d.y())<=.295&&Math.abs(d.x())<=.285)patch++;
                if(Math.abs(d.y())<=.32&&d.x()<=.085&&d.x()>=Math.max(-.72,.35-delta.norm()))
                    sweep+=previous==null?1:1-previous.chance(p.getKey());
            }
            double priority=sweep/(.55+Math.sqrt(delta.norm())+.15*Math.abs(
                    org.frcworldstate.core.Geometry.angle(yaw-from.headingRad())));
            all.add(new Target(id,dest,patch,priority));
        }
        all.sort(Comparator.comparingDouble(Target::priority).reversed().thenComparingInt(Target::id));
        var ordered=new ArrayList<Target>();
        for(var a:all)if(ordered.stream().noneMatch(b->near(a.id,b.id)))ordered.add(a);
        for(var a:all)if(!ordered.contains(a))ordered.add(a);
        return ordered;
    }
    private boolean near(int a,int b){
        return live.observed().balls.get(a).subtract(live.observed().balls.get(b)).norm()<.56;
    }

    private Leg plan(Target target,Leg previous){
        // A scratch pose goes through the same A*, swerve timing and crossing checks.
        var work=new LiveSim(false);
        Pose2 from=previous==null?live.pose():previous.goal;
        work.x=from.position().x();work.y=from.position().y();work.yaw=from.headingRad();
        if(previous==null){work.vx=live.vx;work.vy=live.vy;work.omega=live.omega;}
        work.traffic=live.traffic;
        work.elapsed=live.elapsed+(previous==null?0:previous.seconds());
        work.plans=live.plans;work.goal=target.goal.position();
        work.route=work.direct(target.goal,map,start);
        if(work.route==null)return null;
        work.schedule(map,start);
        if(work.route==null)return null;
        var pred=live.temporal()&&previous!=null
            ?new Approach(work.route,live.observed(),live.plans,target.id,target.patch,work.wait,false,
                live.stress.sensor,live.net,live.elapsed,previous.seconds())
            :live.forecast(work.route,target.id,target.patch,work.wait);
        return new Leg(target.id,target.goal,work.route,pred,work.detours>0);
    }

    static double gain(Leg first,Leg next){
        double extra=0;
        for(int id:first.forecast.probabilities.keySet())
            extra+=(1-first.chance(id))*next.chance(id);
        return extra;
    }
    private Future expand(Leg leg,Escape.Check check){
        Leg next=null;
        double gain=0,rate=0;
        int tested=0;
        for(var target:targets(leg.goal,leg)){
            if(!timeLeft()||tested++>=2)break;
            Leg option=plan(target,leg);
            if(option==null)continue;
            double extra=gain(leg,option),r=extra/(option.seconds()+OVERHEAD);
            if(r>rate){rate=r;gain=extra;next=option;}
        }
        double utility=leg.forecast.estimate+DISCOUNT*gain;
        double time=leg.seconds()+OVERHEAD+(next==null?0:DISCOUNT*(next.seconds()+OVERHEAD));
        return new Future(leg,next,gain,utility/(time+check.extraSeconds()),check);
    }

    Decision choose(boolean incumbentDetour){
        var actions=new ArrayList<Leg>();
        if(live.route!=null){
            var end=live.route.sample(live.route.duration());
            actions.add(new Leg(live.chosen,new Pose2(live.goal,end.headingRadians()),live.route,
                    live.forecast(live.route,live.chosen,live.patch,live.wait),incumbentDetour));
        }
        for(var target:targets(live.pose(),null)){
            if(actions.size()>=7||!timeLeft())break;
            if(target.id==live.chosen&&live.route!=null)continue;
            var leg=plan(target,null);
            if(leg!=null)actions.add(leg);
        }
        if(actions.isEmpty())return null;
        var results=new ArrayList<Future>();
        for(var leg:actions){
            var check=live.escape==null?Escape.OFF:live.escape.assess(live,map,leg);
            if(!check.veto())results.add(expand(leg,check));
        }
        if(results.isEmpty())return null;
        // If a deadline cut off expansion, prefer the checked incumbent over
        // mixing complete two-step scores with arbitrarily truncated futures.
        if(!timeLeft() && live.route!=null)return null;
        results.sort(Comparator.comparingDouble(Future::score).reversed());
        if(live.escape!=null){
            var best=results.get(0);
            if(results.stream().anyMatch(f->f.rawRate()>best.rawRate()))live.escape.reranked++;
            live.escape.selected=best.escape;
        }
        return new Decision(live.route==null?-1:live.chosen,List.copyOf(results));
    }
    static void test(){
        int changed=0,twoStep=0;
        for(int seed:new int[]{1086,8101,8107}){
            var s=new LiveSim();s.start(seed,true,true);s.learned=true;
            var before=new LinkedHashMap<>(s.intake.balls);
            s.paused=true;s.tick();
            if(s.elapsed!=0||!before.equals(s.intake.balls)||s.intake.collected!=0)
                throw new AssertionError("branch execution leaked into the current scene");
            s.paused=false;
            for(int i=0;i<3000&&!s.done;i++){
                if(s.decision!=null && s.t==0 && s.wait<1e-6){
                    var decision=s.decision;
                    var best=decision.best();
                    if(best.first().route()!=s.route||s.chosen!=best.first().id())throw new AssertionError("winner ignored");
                    if(s.chosen!=decision.incumbent())changed++;
                    if(best.second()!=null)twoStep++;
                    for(var f:decision.futures()){
                        if(f.score()>best.score()||!Double.isFinite(f.score()))throw new AssertionError("ranking");
                        if(f.first().forecast().estimate+f.extra()>s.intake.balls.size()+1e-8)
                            throw new AssertionError("double-counted forecast");
                        if(f.second()!=null&&f.first().chance(f.second().id())>=.5)
                            throw new AssertionError("reselected likely pickup");
                    }
                }
                s.tick();
            }
            if(!s.done||s.guardStops!=0||s.intake.collected!=before.size())
                throw new AssertionError("model run failed on "+seed);
        }
        if(changed==0||twoStep==0)throw new AssertionError("learned selector never changed the action");
        System.out.println("Model execution passed, "+changed+" changes and "+twoStep+" two-step choices");
    }
}
