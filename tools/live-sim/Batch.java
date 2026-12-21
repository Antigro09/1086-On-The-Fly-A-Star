package frc.robot.kitbot;

import java.io.*;
import java.util.Locale;
import java.nio.file.*;

final class Batch {
    static void run(String[] args)throws Exception{
        int first=Integer.parseInt(args[1]),runs=Integer.parseInt(args[2]);
        try(var log=new PrintWriter(Files.newBufferedWriter(Path.of(args[3]),StandardOpenOption.CREATE_NEW))){
            log.println(Approach.HEADER);
            System.out.println("seed,collected,left,approaches,sim_seconds,yields,delay,detours,min_gap,stops,status");
            for(int i=0;i<runs;i++){
                var s=episode(first+i,log);
                System.out.printf(Locale.ROOT,"%d,%d,%d,%d,%.2f,%d,%.2f,%d,%.4f,%d,%s%n",
                    s.seed,s.intake.collected,s.intake.balls.size(),s.finished,s.elapsed,s.holds,
                    s.waited,s.detours,s.minGap,s.guardStops,s.status);
                if(log.checkError())throw new IOException("could not write samples");
            }
        }
    }
    static LiveSim episode(long seed,PrintWriter log){
        var s=new LiveSim();
        s.log=log;s.start(seed,true,true);
        int initial=s.intake.serial;
        for(int i=0;i<3000&&!s.done;i++){
            s.tick();
            if(s.intake.collected+s.intake.balls.size()!=initial)throw new AssertionError("lost or duplicate ball");
        }
        return s;
    }
    static void replay(String[] args)throws Exception{
        var s=new LiveSim();s.start(Long.parseLong(args[1]),true,true);
        var display=new Display();
        var dir=Files.createDirectory(Path.of(args[2]));
        var image=new java.awt.image.BufferedImage(Display.WIDTH*2,
                2*(Display.HEIGHT+Display.TOP+Display.BOTTOM),java.awt.image.BufferedImage.TYPE_INT_RGB);
        int last=-1,remaining=25;
        for(int frame=0;frame<1500&&remaining>0;frame++){
            if(!s.done){s.tick();s.tick();}else remaining--;
            if(s.plans!=last||s.done&&remaining==25){
                System.out.printf(Locale.ROOT,"%.2fs   %s   collected %d   forecast %.2f   detours %d%n",
                        s.elapsed,s.status,s.intake.collected,s.action==null?-1:s.action.estimate,s.detours);
                last=s.plans;
            }
            var g=image.createGraphics();display.draw(g,s,image.getWidth(),image.getHeight());g.dispose();
            javax.imageio.ImageIO.write(image,"jpg",dir.resolve(String.format(Locale.ROOT,"%05d.jpg",frame)).toFile());
        }
    }
    static void test(){
        var s=new LiveSim();
        s.start(1086,true,true);s.paused=true;s.tick();
        var initial=s.intake.serial;
        if(s.elapsed!=0||s.intake.collected!=0||s.action==null)throw new AssertionError("paused");
        if(Approach.weights==null||s.action.estimate<0||s.action.estimate>initial)
            throw new AssertionError("bad shadow model");
        var pose=s.pose();
        var pickup=new Pickup();
        pickup.add(pose.toField(LiveSim.point(-.49,0)));
        pickup.add(pose.toField(LiveSim.point(.49,.4)));
        pickup.add(pose.toField(LiveSim.point(.49,.1)));
        pickup.sweep(pose,pose,s.map(),0);
        pickup.sweep(pose,pose,s.map(),0);
        if(pickup.collected!=1||pickup.balls.containsKey(3))throw new AssertionError("intake footprint");
        if(Traffic.segmentDistance(LiveSim.point(-1,0),LiveSim.point(1,0))>1e-8)
            throw new AssertionError("crossing");
        int detours=0,holds=0;
        for(int seed=1080;seed<1090;seed++){
            s=episode(seed,null);
            if(!s.done||s.finished<2||!s.intake.balls.isEmpty()||s.guardStops!=0||s.minGap<.025)
                throw new AssertionError("incomplete or blocked "+seed+" "+s.status);
            detours+=s.detours;holds+=s.holds;
            if(seed==1086 && initial!=s.intake.collected)throw new AssertionError("seed replay");
        }
        if(detours<1||holds<1)throw new AssertionError("traffic cases not exercised");
        System.out.println("10 collection runs passed, "+holds+" yields, "+detours+" detours");
    }
}
