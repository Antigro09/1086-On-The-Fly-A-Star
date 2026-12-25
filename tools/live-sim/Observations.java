package frc.robot.kitbot;

import java.util.*;
import org.frcworldstate.core.Geometry.Vec2;

/** Synthetic field-coordinate detections. Stable IDs approximate an upstream associator.
 * Key random draws by seed, frame and object so divergence cannot shift either noise stream. */
final class Observations {
    static final int PERIOD=3, DELAY=3;
    record Frame(int tick,Map<Integer,Vec2> pieces,double[] lanes,double[] x,Vec2 observer){
        Frame(int tick,Map<Integer,Vec2> pieces,double[] lanes){this(tick,pieces,lanes,null,null);}
    }
    final Crossings.Estimate robots;
    final boolean temporal,v4;
    final Map<Integer,BallMemory> memory=new HashMap<>();
    Vec2 predict(int id,double time){
        var m=memory.get(id);
        return m==null?tracks.balls.get(id):m.at(time);
    }
    final Pickup tracks=new Pickup();
    final Map<Integer,Double> seen=new HashMap<>(),scatter=new HashMap<>();
    final Set<Integer> confirmed=new HashSet<>();
    final ArrayDeque<Frame> queue=new ArrayDeque<>();
    final long seed;
    int missed,attempts,lostFrames,dropUntil=Integer.MIN_VALUE,lastFrameMisses;
    Observations(Roaming.Estimate measured){
        seed=0; temporal=v4=true; robots=measured;
    }
    Observations(long seed){this(seed,false,false);}
    Observations(long seed,boolean free,boolean temporal){
        this(seed,free,temporal,false,false);
    }
    Observations(long seed,boolean free,boolean temporal,boolean v4,boolean turns){
        this.v4=v4;this.seed=seed;this.temporal=temporal;
        robots=turns?new TurnEstimate():free?new Roaming.Estimate():new Crossings.Estimate();
    }
    private Random noise(int tick,int id){
        return new Random((seed*0xBB67AE8584CAA73BL)^(tick*0x9E3779B97F4A7C15L)^(id*0x45d9f3bL));
    }
    void capture(int tick,Pickup field,Traffic truth,Vec2 observer){
        var r=noise(tick,0);
        if(r.nextDouble()<.022)dropUntil=tick+PERIOD*(2+r.nextInt(4));
        boolean blackout=tick<dropUntil;
        if(blackout)lostFrames++;
        var detections=new LinkedHashMap<Integer,Vec2>();
        int before=missed;
        for(var e:field.balls.entrySet()){
            int id=e.getKey();
            var p=e.getValue();
            var n=noise(tick,id);
            double d=p.subtract(observer).norm();
            attempts++;
            if(blackout||n.nextDouble()<.10+Math.min(.23,.017*d)){missed++;continue;}
            double sigma=.013+.0045*d;
            detections.put(id,new Vec2(p.x()+sigma*n.nextGaussian(),p.y()+sigma*n.nextGaussian()));
        }
        double[] lanes={Double.NaN,Double.NaN},x=truth.lanes()?null:lanes.clone();
        for(int i=0;i<lanes.length;i++){
            var n=noise(tick,-1-i);
            attempts++;
            if(blackout||n.nextDouble()<.09){missed++;continue;}
            if(x!=null)x[i]=truth.at(i,tick*LiveSim.DT).x()+.023*n.nextGaussian();
            lanes[i]=truth.at(i,tick*LiveSim.DT).y()+.023*n.nextGaussian();
        }
        lastFrameMisses=missed-before;
        queue.add(new Frame(tick,detections,lanes,x,observer));
    }
    void deliver(int tick){
        while(!queue.isEmpty()&&queue.peek().tick+DELAY<=tick){
            Frame f=queue.remove();
            double t=f.tick*LiveSim.DT;
            for(int i=0;i<2;i++)if(Double.isFinite(f.lanes[i])){
                if(robots instanceof Roaming.Estimate r)r.accept(i,new Vec2(f.x[i],f.lanes[i]),t);
                else robots.accept(i,f.lanes[i],t);
            }
            for(var e:f.pieces.entrySet()){
                int id=e.getKey();
                if(confirmed.contains(id))continue;
                Vec2 z=e.getValue(),old=tracks.balls.get(id);
                if(temporal){
                    var m=memory.computeIfAbsent(id,k->new BallMemory(v4));
                    m.observe(t,z,f.observer);
                    tracks.balls.put(id,m.at(t));scatter.put(id,m.fit.residual());seen.put(id,m.last);
                    continue;
                }
                double innovation=old==null?0:z.subtract(old).norm();
                double alpha=old==null||innovation>.15?.84:.36;
                tracks.balls.put(id,old==null?z:old.scale(1-alpha).add(z.scale(alpha)));
                scatter.put(id,.7*scatter.getOrDefault(id,.06)+.3*innovation);
                seen.put(id,t);
            }
        }
        double now=tick*LiveSim.DT;
        tracks.balls.keySet().removeIf(id->age(id,now)>(temporal?BallMemory.TTL:.54));
        if(temporal){
            memory.keySet().retainAll(tracks.balls.keySet());
            tracks.balls.replaceAll((id,p)->memory.get(id).at(now));
        }
    }
    void confirm(int id){
        // An ideal intake beam break associated to the entering track. Reject delayed ghosts.
        confirmed.add(id);tracks.balls.remove(id);memory.remove(id);
    }
    double age(int id,double now){return now-seen.getOrDefault(id,now);}
    private Vec2 prior,drive=Roller.ZERO;
    void update(int tick,Pickup field,Traffic truth,Vec2 position){
        if(tick%PERIOD==0)capture(tick,field,truth,position);
        deliver(tick);
        if(v4&&tick%PERIOD==0){
            if(prior!=null)drive=position.subtract(prior).scale(1/(PERIOD*LiveSim.DT));
            prior=position;
        }
        if(temporal)for(var m:memory.values())m.assess(tick*LiveSim.DT,position,robots,drive);
        if(v4)tracks.balls.replaceAll((id,p)->memory.get(id).at(tick*LiveSim.DT));
    }
}
