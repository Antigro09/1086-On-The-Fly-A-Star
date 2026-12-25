package frc.robot.kitbot;

import java.util.*;
import org.frcworldstate.core.Geometry.Vec2;

/** One independent V5 turn estimator per tracked face. No future truth or fixed lane IDs. */
final class MeasuredTraffic extends Roaming.Estimate {
    static final class Track {
        final TurnEstimate filter=new TurnEstimate();
        final long id;
        double radius;
        Track(long id){this.id=id;}
    }
    private final Map<Long,Track> byId=new LinkedHashMap<>();
    final List<Track> active=new ArrayList<>();
    void resetTracks(){byId.clear();active.clear();}

    void forgetStale(double t){byId.values().removeIf(b->b.filter.age(0,t)>.4);}

    void observe(V5Frame f,double t){
        for(var e:f.opponents().entrySet()){
            var b=byId.computeIfAbsent(e.getKey(),Track::new);
            var z=e.getValue();
            double dt=b.filter.age(0,t);
            if(dt<=.4&&z.point().subtract(b.filter.p[0]).norm()>.15+Roaming.MAX*dt)
                throw new IllegalArgumentException("opponent association or speed outside V5");
            b.filter.accept(0,z.point(),t);
            b.radius=z.radius();
        }
        active.clear();
        active.addAll(byId.values());
    }
    @Override boolean turnAware(){return true;}
    @Override int size(){return active.size();}
    @Override double age(int i,double t){return active.get(i).filter.age(0,t);}
    @Override double margin(int i,double t){return active.get(i).filter.margin(0,t);}
    @Override Vec2 at(int i,double t){return active.get(i).filter.at(0,t);}
    // V5 already budgets a full bumper radius on both sides. A stereo face
    // is not the opponent center, so also reserve its measured extent.
    @Override double padding(int i){return active.get(i).radius;}
}
