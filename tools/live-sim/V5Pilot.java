package frc.robot.kitbot;

import java.io.*;
import java.util.*;
import org.frcworldstate.core.Geometry.Vec2;
import org.frcworldstate.core.PlannerBackend.Obstacle;

/** Offboard V5 planning from measurements only. Never tick the simulation plant. */
final class V5Pilot extends LiveSim {
    // 13.5 inches from center to bumper plus one nominal 75 mm ball radius.
    // The synthetic plant can pass through a ball. There is no physical intake.
    static final double CONTACT=13.5*.0254+Roller.R;
    @Override double standoff(){return CONTACT-.052;}
    final MeasuredTraffic measured=new MeasuredTraffic();
    private List<Obstacle> scene=List.of();
    private final Map<Long,Obstacle> stationary=new LinkedHashMap<>();

    // Losing sight of a fixed obstacle is not evidence that it moved. Aggregate
    // measurements into conservative enclosing disks until the field frame resets.
    private void retain(List<Obstacle> returns){
        for(var b:returns){
            var center=b.centerM();
            long id=1000*Math.round(center.x()*10)+Math.round(center.y()*10);
            var old=stationary.get(id);
            var anchor=old==null?center:old.centerM();
            double radius=b.radiusM()+center.subtract(anchor).norm();
            if(old==null||radius>old.radiusM())
                stationary.put(id,new Obstacle("depth-"+id,anchor,radius,0,Long.MAX_VALUE,false));
        }
        scene=List.copyOf(stationary.values());
    }
    boolean credited(long id){return stress.sensor.confirmed.contains(ids.get(id));}

    private final Map<Long,Integer> ids=new HashMap<>();
    private final Map<Integer,Long> external=new HashMap<>();
    private final Map<Integer,Vec2> lastFix=new HashMap<>();
    private final List<Vec2> visited=new ArrayList<>();
    private final Set<Long> retired=new HashSet<>();
    private long session,seq,capture,now,epoch;
    private boolean released,betweenAllowed;
    private int serial;
    private double retryAt,routeDeadline;
    private int visits;
    private record Hint(Vec2 position,double seen) {}
    private final Map<Integer,Hint> hints=new LinkedHashMap<>();
    private Hint looking;

    // A detour may leave a previously stationary pile out of sight. Only
    // rotate toward it, once, from rest. The route still requires fresh depth.
    private Proposal reacquire(){
        if(looking==null){
            if(moving()||measured.size()!=0||!observed().balls.isEmpty())return null;
            hints.values().removeIf(h->elapsed-h.seen()>4);
            var pos=pose().position();
            looking=hints.values().stream().min(Comparator.comparingDouble(h->h.position().subtract(pos).norm())).orElse(null);
            if(looking==null)return null;
            hints.values().removeIf(h->h.position().subtract(looking.position()).norm()<.56);
        }
        if(measured.size()!=0||elapsed-looking.seen()>6||Math.hypot(vx,vy)>.03)
            return stop("SCAN_INTERRUPTED");
        var delta=looking.position().subtract(pose().position());
        double error=org.frcworldstate.core.Geometry.angle(FuelPlanner.heading(delta)-yaw);
        vx=vy=0;
        double desired=Math.copySign(Math.min(2,Math.min(4*Math.abs(error),Math.sqrt(7*Math.abs(error)))),error);
        omega+=Math.max(-.08,Math.min(.08,desired-omega));
        if(Math.abs(error)<.012&&Math.abs(omega)<.05){
            looking=null;omega=0;dirty=true;
        }
        return output("SCAN");
    }

    V5Pilot() throws IOException {
        // At 30 Hz a unit yaw derivative gain alternates the error sign on
        // each held velocity. Dampen that feedback in this observation loop only.
        super(false,model.withGains(model.translation(),new pathplanning.motion.SwerveModel.Gains(6,0,.25)));
        net=PickupNet.bundled();
        if(net.inputs!=12||net.width!=32||Approach.weights==null)throw new IOException("Missing V5 pickup weights");
        stress=new Stress(this,measured);
        escape=new Escape(true,true,true);
        learned=fuel=true;
        chosen=-1;
        edit();
    }
    @Override List<Obstacle> map(){return scene;}
    @Override Traffic actual(){throw new IllegalStateException("no simulator truth");}
    @Override void tick(){throw new IllegalStateException("use measured frames");}

    record Proposal(long session,long seq,long capture,long now,long target,long next,int count,
                    double score,int exits,double vx,double vy,double omega,String reason) {
        String wire(){
            return "5 "+session+" "+seq+" "+capture+" "+now+" "+target+" "+next+" "+count+" "+
                score+" "+exits+" "+vx+" "+vy+" "+omega+" "+reason;
        }
    }
    private long key(int i){return external.getOrDefault(i,-1L);}
    private Proposal output(String reason){
        var best=decision==null?null:decision.best();
        return new Proposal(session,seq,capture,now,key(chosen),
            best==null||best.second()==null?-1:key(best.second().id()),visits,
            best==null?0:best.score(),best==null?-1:best.escape().exits(),vx,vy,omega,reason);
    }
    private void clearMotion(){
        edit(); chosen=-1; vx=vy=omega=retryAt=t=0;
        stress.avoid.steering=null;
        if(stress.recovering())stress.cancelRetreat(this);
        lastFix.clear();
    }
    private Proposal stop(String reason){
        clearMotion();
        released=betweenAllowed=false;
        looking=null;hints.clear();
        return output(reason);
    }
    void invalidate(){stop("HOLD");}
    private void newSession(long id){
        if(retired.contains(id))throw new IllegalArgumentException("retired source");
        if(session!=0)retired.add(session);
        session=id;
        ids.clear();external.clear();serial=visits=0;
        visited.clear();stationary.clear();
        measured.resetTracks();
        stress=new Stress(this,measured);
        epoch=0;
        invalidate();
    }
    private int index(long id){
        return ids.computeIfAbsent(id,k->{external.put(++serial,k);return serial;});
    }
    private void observe(V5Frame f,boolean collecting){
        var sensor=stress.sensor;
        double stamp=(capture-epoch)*1e-6;
        measured.observe(f,stamp);
        var nextFix=new HashMap<Integer,Vec2>();
        var here=f.atCapture();
        for(var e:f.fuel().entrySet()){
            int id=index(e.getKey());
            var z=e.getValue();
            if(sensor.confirmed.contains(id)||visited.stream().anyMatch(p->p.subtract(z).norm()<.12))continue;
            var local=here.toRobot(z);
            // A count needs consecutive measured fixes on opposite sides of the mouth.
            // Reaching a goal, a model probability or a lost detection cannot count.
            var old=lastFix.get(id);
            if(collecting&&old!=null&&old.x()>CONTACT&&local.x()<=CONTACT
                &&local.x()>=.18&&Math.abs(local.y())<=Roller.WIDTH&&Math.abs(old.y())<=Roller.WIDTH
                &&old.subtract(local).norm()<=.28){
                visits++;visited.add(z);sensor.confirm(id);hints.remove(id);
                continue;
            }
            nextFix.put(id,local);
            var m=sensor.memory.computeIfAbsent(id,k->new BallMemory(true));
            m.observe(stamp,z,here.position());
            if(collecting && m.fit.span()>.18 && m.speedAt(stamp).norm()<.12)
                hints.put(id,new Hint(z,stamp));
            else hints.remove(id);
            sensor.tracks.balls.put(id,m.at(stamp));
            sensor.scatter.put(id,m.fit.residual());
            sensor.seen.put(id,stamp);
        }
        lastFix.clear();
        if(collecting)lastFix.putAll(nextFix);
        sensor.tracks.balls.keySet().removeIf(id->sensor.age(id,elapsed)>BallMemory.TTL);
        sensor.memory.keySet().retainAll(sensor.tracks.balls.keySet());
        // The virtual bumper retires pieces. A projected self-hit on approach
        // must not launch a stationary target away and trigger false re-aiming.
        // Continue modeling measured opponent impacts and free rolling.
        for(var m:sensor.memory.values())m.assess(elapsed,f.position(),measured,Roller.ZERO);
        sensor.tracks.balls.replaceAll((id,p)->sensor.predict(id,elapsed));
    }

    private boolean routeClear(){
        if(route==null)return true;
        var p=pose().position();
        var a=arena(scene);
        for(double k=t;k<route.duration()+.06;k+=.06){
            var q=route.sample(k);
            var b=point(q.x(),q.y());
            if(!FuelPlanner.clear(a,p,b,scene,1))return false;
            p=b;
        }
        return true;
    }

    Proposal accept(V5Frame f){
        if(f.session()!=session)newSession(f.session());
        else if(f.sequence()<=seq||f.capture()<=capture||f.now()<=now)return stop("OUT_OF_ORDER");
        long dt=epoch==0?20000:f.now()-now;
        if(epoch==0)epoch=f.capture();
        seq=f.sequence();capture=f.capture();now=f.now();
        elapsed=(now-epoch)*1e-6;
        retain(f.obstacles());
        x=f.position().x();y=f.position().y();yaw=f.yaw();
        vx=f.velocity().x();vy=f.velocity().y();omega=f.spin();
        boolean live=f.enabled()&&f.rb()&&!f.manual();
        if(!live||dt>60000||dt<10000||!released){
            var idle=stop(!f.enabled()?"DISABLED":f.manual()?"MANUAL":!f.rb()?"RELEASED":
                !released?"RELEASE_RB":"TIME_GAP");
            if(!f.enabled()||f.manual())measured.resetTracks();
            else if(!f.rb())measured.forgetStale((capture-epoch)*1e-6);
            released=f.enabled()&&!f.rb()&&!f.manual()&&f.velocity().norm()<.03&&Math.abs(f.spin())<.05;
            observe(f,false);
            return idle;
        }
        observe(f,true);
        betweenAllowed=true;
        return advance(f,dt);
    }

    // A scheduled odometry step is never a new camera fix. No new IDs,
    // confidence, contact events or updates to observation timestamps.
    Proposal between(V5Frame f){
        if(!betweenAllowed||!released||!f.enabled()||!f.rb()||f.manual()
            ||session!=f.session()||seq!=f.sequence()||capture!=f.capture()
            ||f.now()-now!=20000||!f.fuel().isEmpty()||!f.opponents().isEmpty()
            ||!f.obstacles().isEmpty())return stop("INTERFRAME_REJECTED");
        betweenAllowed=false;
        now=f.now();
        elapsed=(now-epoch)*1e-6;
        x=f.position().x();y=f.position().y();yaw=f.yaw();
        vx=f.velocity().x();vy=f.velocity().y();omega=f.spin();
        return advance(f,20000);
    }
    private Proposal advance(V5Frame f,long dt){
        if(stress.stale(elapsed))return stop("TRAFFIC_LOST");
        if(!routeClear())return stop("MAP_CHANGED");
        if(!FuelPlanner.clear(arena(scene),f.position(),f.position(),scene,1))return stop("BLOCKED");
        if(chosen>0&&route!=null&&!stress.sensor.confirmed.contains(chosen)
             &&(!observed().balls.containsKey(chosen)||stress.sensor.age(chosen,elapsed)>.15))
            return stop("TARGET_LOST");
        if(route!=null&&elapsed>routeDeadline)return stop("NO_PROGRESS");
        if(route==null&&!braking&&!stress.recovering()&&stress.avoid.steering==null){
            var scan=reacquire();
            if(scan!=null)return scan;
            if(observed().balls.isEmpty()){
                clearMotion();
                return output("WAIT_FOR_FUEL");
            }
            if(elapsed>=retryAt)dirty=true;
        }
        if(dirty){
            solve();
            if(route!=null){
                if(decision==null||escape.selected.veto())return stop("NO_EXIT");
                if(chosen<1||stress.sensor.age(chosen,elapsed)>.15)return stop("TARGET_LOST");
                routeDeadline=elapsed+route.duration()+wait+1;
            }else retryAt=elapsed+.16;
        }
        // The controller advances in 20 ms steps. Match the route cursor to
        // actual elapsed packet time when a slower camera skips a control tick.
        if(route!=null&&t>0)t=Math.max(0,t+dt*1e-6-DT);
        boolean arrived=advanceController();
        // Cover the 20 ms controller tick and at most one explicit inter-frame tick.
        double horizon=2*DT;
        var step=point(vx,vy);
        var after=f.position().add(f.velocity().add(step).scale(.5*DT)).add(step.scale(DT));
        if(!Double.isFinite(vx+vy+omega)||!FuelPlanner.clear(arena(scene),f.position(),after,scene,1)
            ||!Escape.open(traffic,f.position(),after,elapsed,elapsed+horizon))return stop("STOP_MARGIN");
        if(arrived){
            boolean picked=stress.sensor.confirmed.contains(chosen);
            edit();chosen=-1;
            if(!picked)return stop("UNCONFIRMED");
            return output("NEXT_CLUSTER");
        }
        return output(stress.avoid.steering!=null?"EVADE":stress.recovering()?"RECOVER":
            braking?"BRAKE":route==null?"RECHECK":wait>0?"YIELD":"FOLLOW");
    }
}
