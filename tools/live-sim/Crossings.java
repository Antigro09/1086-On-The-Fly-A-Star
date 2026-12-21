package frc.robot.kitbot;

import java.util.Random;
import org.frcworldstate.core.Geometry.Vec2;

/** Private environment timeline. Only the sensor, collision referee and viewer query this. */
final class Crossings extends Traffic {
    static final double LOW=.95, HIGH=LiveSim.H-LOW, ACCEL=3.4;
    private final double[][] y=new double[2][3301];
    Crossings(long seed){
        super(0,true);
        for(int i=0;i<2;i++){
            var rng=new Random(seed*2389+98765+i);
            double pos=LOW+rng.nextDouble()*(HIGH-LOW);
            double v=0,target=0;
            int next=0;
            for(int k=0;k<y[i].length;k++){
                y[i][k]=pos;
                if(k>=next){
                    double sign=rng.nextBoolean()?1:-1;
                    if(pos<LOW+.75)sign=1;
                    if(pos>HIGH-.75)sign=-1;
                    target=rng.nextDouble()<.17?0:sign*(1.2+1.65*rng.nextDouble());
                    next=k+24+rng.nextInt(88);
                }
                // Turn before hitting the wall, even when the target speed just changed.
                double stop=v*v/(2*ACCEL)+.09;
                if(pos<LOW+stop&&target<0)target=-target;
                if(pos>HIGH-stop&&target>0)target=-target;
                v+=Math.max(-ACCEL*LiveSim.DT,Math.min(ACCEL*LiveSim.DT,target-v));
                pos=Math.max(LOW,Math.min(HIGH,pos+v*LiveSim.DT));
            }
        }
    }
    @Override Vec2 at(int i,double time){
        double f=Math.max(0,Math.min(y[i].length-1,time/LiveSim.DT+20));
        int k=(int)f;
        return new Vec2(LANES[i],y[i][k]+(f-k)*(y[i][Math.min(y[i].length-1,k+1)]-y[i][k]));
    }
    @Override Slot schedule(pathplanning.motion.SwerveTrajectory r,double now,boolean canWait){
        throw new IllegalStateException("Controller cannot read future opponents");
    }

    /** Short constant-velocity forecast with a soft stop at the edge of the lane. */
    static final class Estimate extends Traffic {
        private final double[] last={Double.NEGATIVE_INFINITY,Double.NEGATIVE_INFINITY};
        private final double[] y=new double[2],speed=new double[2];
        Estimate(){super(0,true);}
        void accept(int i,double measurement,double time){
            double dt=time-last[i];
            if(dt<=0)return;
            if(dt>.35){
                y[i]=measurement;speed[i]=0;
            }else{
                double pred=y[i]+dt*speed[i],error=measurement-pred;
                y[i]=pred+.76*error;
                speed[i]=Math.max(-3,Math.min(3,speed[i]+.27*error/dt));
            }
            last[i]=time;
        }
        double age(int i,double time){return time-last[i];}
        // A bounded acceleration envelope for the imminent crossing only.
        double extreme(int i,double now,double horizon,int sign){
            double v=Math.min(2.85,speed[i]*sign+.35);
            double ramp=Math.min(horizon,(2.85-v)/ACCEL);
            double distance=v*ramp+ACCEL*ramp*ramp*.5+(horizon-ramp)*2.85;
            double pos=at(i,now).y()+sign*(distance+.09);
            return Math.max(LOW,Math.min(HIGH,pos));
        }
        @Override Vec2 at(int i,double time){
            double ahead=Math.max(0,Math.min(1.65,age(i,time)));
            return new Vec2(LANES[i],Math.max(LOW,Math.min(HIGH,y[i]+speed[i]*ahead)));
        }
    }
}
