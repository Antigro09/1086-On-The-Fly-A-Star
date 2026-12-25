package frc.robot.kitbot;

import static frc.robot.kitbot.StressTest.require;
import java.util.NoSuchElementException;

/** End-to-end measured-frame checks. No display, simulator truth, HAL or network. */
public final class ObservedV5Test {
    private static final String RELEASE="1 0 0", RB="1 1 0";
    private static final String FUEL="1 4294967307 3.4 3.9 ";
    private static final String CLEAR=FUEL+"0 0";
    private static final String TRAFFIC="3 12 9 2 .24 13 10 4 .28 4294967308 11 6 .37 0";

    private static String row(int seq,String controls,String scene){
        return row(seq,controls,scene,1.6,1.6);
    }
    private static String row(int seq,String controls,String scene,double x,double captureX){
        long now=1_000_000L+20_000L*seq;
        return "5 7 "+seq+" "+(now-40_000)+" "+now+" "+controls+" "+x+" 3.5 0 0 0 0 "+
                captureX+" 3.5 0 "+scene;
    }
    private static V5Pilot.Proposal tick(V5Pilot pilot,int seq,String controls,String scene){
        return pilot.accept(V5Frame.parse(row(seq,controls,scene)));
    }
    private static void stopped(V5Pilot.Proposal p,String reason){
        require(p.reason().equals(reason)&&p.vx()==0&&p.vy()==0&&p.omega()==0,
                "expected stationary "+reason+" but got "+p);
    }
    private static void reject(String wire){
        try { V5Frame.parse(wire); throw new AssertionError("accepted "+wire); }
        catch(IllegalArgumentException | NoSuchElementException expected) { }
    }
    private static void framing(){
        String line=row(0,RB,CLEAR);
        reject(line.replace("960000","899999"));
        reject(line.replace("960000","1000001"));
        reject(line.replace("3.4","NaN"));
        reject(line.replace("3.4","-1"));
        reject(row(0,RB,"2 11 3 4 11 4 5 0 0"));
        reject(row(0,RB,"0 2 12 3 4 .3 12 4 5 .3 0"));
        reject(row(0,RB,"0 0 1 2 3 -1"));
        reject(line+" garbage");
        reject(line.substring(0,line.length()-2));
    }
    private static void interlocks() throws Exception {
        var p=new V5Pilot();
        stopped(tick(p,0,RB,CLEAR),"RELEASE_RB");
        stopped(tick(p,1,RELEASE,CLEAR),"RELEASED");
        var plan=tick(p,2,RB,CLEAR);
        require(plan.target()==4294967307L&&plan.reason().equals("FOLLOW")&&plan.exits()>0,
            "missing observed route "+plan);
        require(p.measured.size()==0&&p.stress.truth==null,"invented opponents");
        stopped(tick(p,2,RB,CLEAR),"OUT_OF_ORDER");
        stopped(tick(p,3,RB,CLEAR),"RELEASE_RB");
        stopped(tick(p,4,RELEASE,CLEAR),"RELEASED");
        stopped(tick(p,8,RB,CLEAR),"TIME_GAP");
        stopped(tick(p,9,RELEASE,CLEAR),"RELEASED");
        stopped(tick(p,10,"1 1 1",CLEAR),"MANUAL");
        stopped(tick(p,11,"0 1 0",CLEAR),"DISABLED");
        stopped(tick(p,12,RELEASE,CLEAR),"RELEASED");
        p.invalidate(); // Worker got HOLD instead of a paired frame.
        stopped(tick(p,13,RB,CLEAR),"RELEASE_RB");
        stopped(tick(p,14,RELEASE,CLEAR),"RELEASED");
        stopped(p.accept(V5Frame.parse(row(15,RB,CLEAR).replaceFirst("5 7 ","5 8 "))),"RELEASE_RB");
        try { tick(p,16,RELEASE,CLEAR); throw new AssertionError("accepted retired session"); }
        catch(IllegalArgumentException expected) { }
    }
    private static void observations() throws Exception {
        var p=new V5Pilot();
        tick(p,0,RELEASE,CLEAR);
        tick(p,1,RB,CLEAR);
        stopped(tick(p,2,RB,FUEL+"0 1 2.1 3.6 .25"),"MAP_CHANGED");

        tick(p,3,RELEASE,CLEAR);
        require(p.map().size()==1,"forgot static obstacle outside the camera");
        p=new V5Pilot();
        tick(p,0,RELEASE,CLEAR);
        tick(p,1,RB,CLEAR);
        var r=tick(p,2,RB,"0 0 0");
        for(int i=3;i<15&&r.reason().equals("FOLLOW");i++)r=tick(p,i,RB,"0 0 0");
        stopped(r,"TARGET_LOST");
        require(r.count()==0,"missing fuel became a pickup");

        p=new V5Pilot();
        tick(p,0,RELEASE,"0 "+TRAFFIC);
        tick(p,1,RB,"0 "+TRAFFIC);
        tick(p,2,RB,"0 "+TRAFFIC.replace("11 6 ","11 6.03 "));
        require(p.measured.size()==3&&p.measured.active.get(2).id==4294967308L&&
            p.measured.padding(2)==.37&&p.measured.at(2,p.elapsed+.3).y()>6.03,
            "third opponent lost identity, extent or forecast");
        r=tick(p,3,RB,"0 0 0");
        for(int i=4;i<30&&r.reason().equals("WAIT_FOR_FUEL");i++)r=tick(p,i,RB,"0 0 0");
        stopped(r,"TRAFFIC_LOST");
    }
    private static void contact() throws Exception {
        var p=new V5Pilot();
        // x=2.01 is 41 cm ahead of the *current* pose. In the delayed frame
        // the center is still 43 cm ahead. Count only the observed crossing.
        String near="2 11 3.4 3.9 12 2.01 3.5 0 0";
        p.accept(V5Frame.parse(row(0,RELEASE,near,1.56,1.56)));
        var first=V5Frame.parse(row(1,RB,near,1.58,1.56));
        var second=V5Frame.parse(row(2,RB,near,1.60,1.58));
        require(p.accept(first).count()==0,"pickup without a previous fix");
        require(p.accept(second).count()==0,"used current pose to anticipate contact");
        require(tick(p,3,RB,near).count()==1,"missed observed crossing");
        require(tick(p,4,RB,near).count()==1,"repeated contact");
        String newId=near.replace("12 2.01","13 2.01");
        tick(p,5,RB,newId.replace("2.01","2.04"));
        require(tick(p,6,RB,newId).count()==1,"recounted stationary fuel under new id");
    }
    private static void cadence() throws Exception {
        var p=new V5Pilot();
        tick(p,0,RELEASE,CLEAR);
        tick(p,1,RB,CLEAR);
        var step=V5Frame.parse(row(2,RB,"0 0 0").replace("5 7 2 1000000","5 7 1 980000"));
        var next=p.between(step);
        require(next.reason().equals("FOLLOW")&&next.count()==0&&next.capture()==980000,"invalid odometry tick");
        stopped(p.between(step),"INTERFRAME_REJECTED");
        p=new V5Pilot();
        tick(p,0,RELEASE,CLEAR);
        tick(p,1,RB,CLEAR);
        stopped(p.between(V5Frame.parse(row(2,RB,CLEAR).replace("5 7 2 1000000","5 7 1 980000"))),"INTERFRAME_REJECTED");
    }

    public static void main(String[] args) throws Exception {
        cadence();
        framing();
        interlocks();
        observations();
        contact();
        System.out.println("Observed V5 pairing, release, route guards, three opponents and delayed contact passed");
    }
}
