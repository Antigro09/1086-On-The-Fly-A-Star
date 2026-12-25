package frc.robot.kitbot;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.util.*;

/** Separate JVM, one measured frame in and one expiring suggestion out. No HAL or network. */
public final class V5Worker {
    static String trace(V5Pilot pilot,V5Frame f,V5Frame pose,V5Pilot.Proposal r){
        var s=new StringBuilder();
        s.append("{\"t\":").append(pilot.elapsed).append(",\"x\":").append(pilot.x)
          .append(",\"y\":").append(pilot.y).append(",\"yaw\":").append(pilot.yaw)
          .append(",\"vx\":").append(pose.velocity().x()).append(",\"vy\":").append(pose.velocity().y())
          .append(",\"omega\":").append(pose.spin()).append(",\"status\":\"").append(r.reason())
          .append("\",\"target\":").append(r.target()).append(",\"next\":").append(r.next())
          .append(",\"count\":").append(r.count()).append(",\"exits\":").append(r.exits())
          .append(",\"score\":").append(r.score());
        var balls=new StringJoiner(",","[","]");
        for(var e:f.fuel().entrySet())if(!pilot.credited(e.getKey()))balls.add("["+e.getKey()+","+e.getValue().x()+","+e.getValue().y()+"]");
        var paths=new StringJoiner(",","[","]");
        var bots=new StringJoiner(",","[","]");
        for(int i=0;i<pilot.measured.size();i++){
            var p=pilot.traffic.at(i,pilot.elapsed);
            var v=pilot.traffic.at(i,pilot.elapsed+.04).subtract(p).scale(25);
            bots.add("["+pilot.measured.active.get(i).id+","+p.x()+","+p.y()+","+v.x()+","+v.y()+"]");
            var path=new StringJoiner(",","[","]");
            for(int k=0;k<=12;k++){
                var q=pilot.traffic.at(i,pilot.elapsed+k*.1);
                path.add("["+q.x()+","+q.y()+"]");
            }
            paths.add(path.toString());
        }
        var route=new StringJoiner(",","[","]");
        for(int i=0;i<pilot.path.length;i+=3)route.add("["+pilot.path[i]+","+pilot.path[i+1]+"]");
        var blocks=new StringJoiner(",","[","]");
        for(var b:pilot.map())blocks.add("["+b.centerM().x()+","+b.centerM().y()+","+b.radiusM()+"]");
        return s.append(",\"balls\":").append(balls).append(",\"blocks\":").append(blocks)
            .append(",\"robots\":").append(bots).append(",\"forecasts\":").append(paths)
            .append(",\"path\":").append(route).append('}').toString();
    }

    // Load the A* backend, timing code, pickup net and exit checks before
    // taking the first real request. No warmed history enters the session.
    static void warmUp() throws IOException {
        var scratch=new V5Pilot();
        String sample="0 2.1 2.3 0 0 0 0 2.1 2.3 0 4 1 3.4 2.3 2 3.5 2.5 3 5 3 4 6 3 1 1 9 2 .3 1 4.5 2.7 .28";
        for(int i=1;i<=6;i++){
            long now=i*20_000+500_000;
            scratch.accept(V5Frame.parse("5 1 "+i+" "+(now-40_000)+" "+now+" 1 "+(i%2==0?1:0)+" "+sample));
        }
    }

    public static void main(String[] args)throws Exception {
        if(args.length!=0&&(args.length!=2||!args[0].equals("--trace")))
            throw new IllegalArgumentException("usage: V5Worker [--trace NEW.jsonl]");
        warmUp();
        var pilot=new V5Pilot();
        V5Frame previous=null;
        try(var stream=new BufferedReader(new InputStreamReader(System.in,StandardCharsets.UTF_8));
            var writer=args.length==0?null:Files.newBufferedWriter(Path.of(args[1]),StandardOpenOption.CREATE_NEW)){
            String line;
            while((line=stream.readLine())!=null){
                if(line.equals("HOLD")){
                    pilot.invalidate();
                    System.out.println("HOLD");
                    continue;
                }
                try{
                    boolean between=line.startsWith("BETWEEN ");
                    var f=V5Frame.parse(between?line.substring(8):line);
                    var r=between?pilot.between(f):pilot.accept(f);
                    if(!between)previous=f;
                    if(writer!=null&&previous!=null)writer.write(trace(pilot,previous,f,r)+"\n");
                    System.out.println((between?"BETWEEN ":"")+r.wire());
                }catch(RuntimeException invalid){
                    pilot.invalidate();
                    System.out.println("HOLD");
                    System.err.println("V5 rejected frame: "+invalid);
                }
            }
        }
    }
}
