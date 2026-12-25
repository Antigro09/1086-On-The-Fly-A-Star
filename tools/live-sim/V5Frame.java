package frc.robot.kitbot;

import java.util.*;
import org.frcworldstate.core.Geometry.Vec2;
import org.frcworldstate.core.Geometry.Pose2;
import org.frcworldstate.core.PlannerBackend.Obstacle;

/** Local replay boundary. All positions are already in the same NWU field frame. */
record V5Frame(long session,long sequence,long capture,long now,boolean enabled,boolean rb,
               boolean manual,Vec2 position,double yaw,Vec2 velocity,double spin,Pose2 atCapture,
               Map<Long,Vec2> fuel,Map<Long,Face> opponents,List<Obstacle> obstacles) {
    record Face(Vec2 point,double radius) {}
    static void require(boolean ok) {
        if(!ok)throw new IllegalArgumentException("invalid V5 frame");
    }
    private static class Reader {
        final StringTokenizer fields;
        Reader(String line){
            require(line.length()<=1_000_000);
            fields=new StringTokenizer(line);
        }
        double value(){
            double x=Double.parseDouble(fields.nextToken());
            require(Double.isFinite(x));
            return x;
        }
        long integer(long low,long high){
            long x=Long.parseLong(fields.nextToken());
            require(x>=low&&x<=high);
            return x;
        }
        long id(){return integer(1,1L<<52);}
        boolean flag(){return integer(0,1)==1;}
        Vec2 point(){
            double x=value(),y=value();
            require(x>=0&&x<=LiveSim.W&&y>=0&&y<=LiveSim.H);
            return new Vec2(x,y);
        }
    }
    static V5Frame parse(String line){
        var r=new Reader(line);
        r.integer(5,5);
        long session=r.id(),seq=r.integer(0,1L<<52),capture=r.id(),now=r.id();
        require(capture<=now&&now-capture<=100000);
        boolean enabled=r.flag(),rb=r.flag(),manual=r.flag();
        var pose=r.point();
        double yaw=r.value();
        var velocity=new Vec2(r.value(),r.value());
        double spin=r.value();
        require(velocity.norm()<=LiveSim.model.maxSpeed()+.01&&Math.abs(spin)<=LiveSim.model.maxOmega()+.01);
        var atCapture=new Pose2(r.point(),r.value());
        var fuel=new LinkedHashMap<Long,Vec2>();
        for(long i=r.integer(0,r.fields.countTokens()/3);i>0;i--)
            require(fuel.put(r.id(),r.point())==null);
        var opponents=new LinkedHashMap<Long,Face>();
        for(long i=r.integer(0,r.fields.countTokens()/4);i>0;i--){
            long id=r.id();
            var face=new Face(r.point(),r.value());
            require(face.radius>=.16&&face.radius<=1.6&&opponents.put(id,face)==null);
        }
        var obstacles=new ArrayList<Obstacle>();
        for(long i=r.integer(0,r.fields.countTokens()/3);i>0;i--){
            var p=r.point();
            double radius=r.value();
            require(radius>0&&radius<=12);
            obstacles.add(new Obstacle("depth-"+i,p,radius,0,Long.MAX_VALUE,false));
        }
        require(!r.fields.hasMoreTokens());
        return new V5Frame(session,seq,capture,now,enabled,rb,manual,pose,yaw,velocity,spin,atCapture,
            Collections.unmodifiableMap(fuel),Collections.unmodifiableMap(opponents),List.copyOf(obstacles));
    }
}
