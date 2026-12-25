package frc.robot.kitbot;

import org.frcworldstate.core.Geometry.Vec2;
import pathplanning.motion.SwerveTrajectory;

/** Two independent lane crossings with known simulated schedules. All units SI. */
class Traffic {
    static final double[] LANES = {6.13, 10.41};
    static final double CONTACT = Math.sqrt(2) * .811;
    // Extra room for sampling between checks and for tracking error.
    static final double RESERVE = CONTACT + .19;
    private final double[] phase = new double[2], rate = new double[2];
    private final boolean enabled;

    Traffic(long seed, boolean enabled) {
        this.enabled = enabled;
        var random = new java.util.Random(seed ^ 0xBEEFL);
        for (int i=0;i<2;i++) {
            phase[i] = random.nextDouble()*Math.PI*2;
            rate[i] = .78 + random.nextDouble()*.38;
        }
    }
    boolean turnAware(){return false;}
    boolean lanes(){return true;}
    int size(){return enabled ? 2 : 0;}
    double padding(int i){return 0;}
    Vec2 at(int i,double time){
        return new Vec2(LANES[i],LiveSim.H/2 + 2.94*Math.sin(phase[i]+rate[i]*time));
    }
    double[] poses(double time){
        double[] data = new double[size()*3];
        for(int i=0;i<size();i++){
            var p=at(i,time);
            data[3*i]=p.x(); data[3*i+1]=p.y();
            var v=at(i,time+.01).subtract(p);
            data[3*i+2]=lanes()?Math.copySign(Math.PI/2,v.y()):Math.atan2(v.y(),v.x());
        }
        return data;
    }
    static double segmentDistance(Vec2 a,Vec2 b){
        var d=b.subtract(a);
        double den=d.x()*d.x()+d.y()*d.y();
        double u=den==0?0:Math.max(0,Math.min(1,-(a.x()*d.x()+a.y()*d.y())/den));
        return a.add(d.scale(u)).norm();
    }
    double clearance(Vec2 from,Vec2 to,double now){
        double min=Double.POSITIVE_INFINITY;
        for(int i=0;i<size();i++)
            min=Math.min(min,segmentDistance(from.subtract(at(i,now)),to.subtract(at(i,now+LiveSim.DT)))-CONTACT-padding(i));
        return min;
    }
    record Slot(double delay, Vec2 conflict) {}

    // Check simultaneous occupancy, not whether two paths cross at different times.
    Slot schedule(SwerveTrajectory route,double now,boolean canWait){
        if(!enabled)return new Slot(0,null);
        int n=(int)Math.ceil((route.duration()+.22)/.04);
        Vec2[] samples=new Vec2[n+1];
        for(int i=0;i<=n;i++){
            var p=route.sample(i*.04);
            samples[i]=new Vec2(p.x(),p.y());
        }
        Vec2 conflict=null;
        outer: for(int k=0;k<=(canWait?(lanes()?120:12):0);k++){
            double delay=k*.1;
            for(int j=0;j<size();j++){
                // A waiting robot still occupies the start of its path.
                for(int m=0;m<2 && k>0;m++)
                    if(samples[0].subtract(at(j,now+delay-.05*m)).norm()<RESERVE+padding(j))
                        return new Slot(Double.POSITIVE_INFINITY,conflict);
                for(int i=0;i<=n;i++){
                    if(lanes()&&Math.abs(samples[i].x()-LANES[j])>RESERVE)continue;
                    var other=at(j,now+delay+i*.04);
                    if(samples[i].subtract(other).norm()<RESERVE+padding(j)){
                        if(conflict==null)conflict=other;
                        continue outer;
                    }
                }
            }
            return new Slot(delay,conflict);
        }
        return new Slot(Double.POSITIVE_INFINITY,conflict);
    }
}
