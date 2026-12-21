package frc.robot.kitbot;

import java.util.*;
import org.frcworldstate.core.Geometry.Vec2;

/** Synthetic field-coordinate detections. Stable IDs approximate an upstream associator.
 * Key random draws by seed, frame and object so divergence cannot shift either noise stream. */
final class Observations {
    static final int PERIOD=3, DELAY=3;
    record Frame(int tick,Map<Integer,Vec2> pieces,double[] lanes){}
    final Crossings.Estimate robots=new Crossings.Estimate();
    final Pickup tracks=new Pickup();
    final Map<Integer,Double> seen=new HashMap<>(),scatter=new HashMap<>();
    final Set<Integer> confirmed=new HashSet<>();
    final ArrayDeque<Frame> queue=new ArrayDeque<>();
    final long seed;
    int missed,attempts,lostFrames,dropUntil=Integer.MIN_VALUE,lastFrameMisses;
    Observations(long seed){this.seed=seed;}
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
        double[] lanes={Double.NaN,Double.NaN};
        for(int i=0;i<lanes.length;i++){
            var n=noise(tick,-1-i);
            attempts++;
            if(blackout||n.nextDouble()<.09){missed++;continue;}
            lanes[i]=truth.at(i,tick*LiveSim.DT).y()+.023*n.nextGaussian();
        }
        lastFrameMisses=missed-before;
        queue.add(new Frame(tick,detections,lanes));
    }
    void deliver(int tick){
        while(!queue.isEmpty()&&queue.peek().tick+DELAY<=tick){
            Frame f=queue.remove();
            double t=f.tick*LiveSim.DT;
            for(int i=0;i<2;i++)if(Double.isFinite(f.lanes[i]))robots.accept(i,f.lanes[i],t);
            for(var e:f.pieces.entrySet()){
                int id=e.getKey();
                if(confirmed.contains(id))continue;
                Vec2 z=e.getValue(),old=tracks.balls.get(id);
                double innovation=old==null?0:z.subtract(old).norm();
                double alpha=old==null||innovation>.15?.84:.36;
                tracks.balls.put(id,old==null?z:old.scale(1-alpha).add(z.scale(alpha)));
                scatter.put(id,.7*scatter.getOrDefault(id,.06)+.3*innovation);
                seen.put(id,t);
            }
        }
        tracks.balls.keySet().removeIf(id->age(id,tick*LiveSim.DT)>.54);
    }
    void confirm(int id){
        // An ideal intake beam break associated to the entering track. Reject delayed ghosts.
        confirmed.add(id);tracks.balls.remove(id);
    }
    double age(int id,double now){return now-seen.getOrDefault(id,now);}
    void update(int tick,Pickup field,Traffic truth,Vec2 position){
        if(tick%PERIOD==0)capture(tick,field,truth,position);
        deliver(tick);
    }
}
