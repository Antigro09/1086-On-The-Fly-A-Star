package pathplanning.dashboard;

import static pathplanning.dashboard.JsonSupport.*;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.node.ObjectNode;
import java.nio.BufferUnderflowException;
import java.nio.ByteBuffer;
import java.util.Base64;
import java.util.HashSet;
import java.util.function.LongSupplier;

/** Display only, never a planner input. Mirrors Kitbot StudioWire, including legacy SD installs. */
final class StudioFeed {
    private static final String[] MODES = {"TRACK","MANUAL","SHADOW","ASSIST","AUTO"};
    private static final String[] GUARDS = {"UNKNOWN","CLEAR","BLOCKED","UNVERIFIED"};
    private static final String[] VERDICTS = {"OTHER","CHECKED","BOUND","LIMIT","BUDGET",
        "NO_PATH","NO_TRAJECTORY","TIMEOUT","TOO_CLOSE","OBSTRUCTED","OUT_OF_BOUNDS","OCCLUDED"};
    private static final long FRESH_US = 250_000;
    static final int MAX_BYTES = 32768, MAX_ENCODED = (MAX_BYTES+2)/3*4;
    private final LongSupplier clock;
    private long received, sent, bridgeAge, lifetime;
    private ObjectNode last;

    StudioFeed(LongSupplier nanoTime) { clock = nanoTime; }

    synchronized ObjectNode ingest(JsonNode input) {
        if (optionalBoolean(input,"clear",false)) { last=null; return object().put("accepted",true); }
        long age = integer(input,"ageUs",0,FRESH_US-1);
        var data = decode(text(input,"packet",MAX_ENCODED));
        long stamp = data.get("stamp").longValue();
        long now = clock.getAsLong();
        if (last!=null && now-received < FRESH_US*1000L && stamp<=sent)
            throw bad("Stale or duplicate robot snapshot");
        // Old MANUAL firmware reports its local pose on Field2d, independently of Studio.
        // Never infer a field origin or associate this asynchronous pose with a plan.
        if (input.has("local")) {
            check(data.path("version").intValue()==1 && "MANUAL".equals(data.path("mode").asText())
                    && data.path("healthy").booleanValue());
            var local = object(input.get("local"),"local");
            long sample = integer(local,"stamp",1,(1L<<53)-1);
            long poseAge = stamp+age-sample;
            check(poseAge>=0 && poseAge<FRESH_US);
            data.putObject("odom").put("x",JsonSupport.number(local,"x",-10000,10000))
                .put("y",JsonSupport.number(local,"y",-10000,10000)).put("a",JsonSupport.number(local,"a",-1e6,1e6))
                .put("stamp",sample);
        }
        last=data; received=now; bridgeAge=age; sent=stamp;
        lifetime=data.get("ttl").longValue();
        return object().put("accepted",true);
    }

    synchronized ObjectNode get() {
        long age = bridgeAge + Math.max(0,(clock.getAsLong()-received)/1000);
        if (last==null || age>=FRESH_US) return object().put("connected",false);
        var out = last.deepCopy().put("ageMs",age/1000.).put("connected",true);
        if (out.has("odom")) {
            long localAge = sent+age-out.get("odom").get("stamp").longValue();
            if (localAge>=FRESH_US) out.remove("odom");
            else out.put("odomAgeMs",localAge/1000.);
        }
        if (age>=lifetime) {
            if (lifetime>0) out.put("expired",true);
            out.putArray("path");
            out.remove(java.util.List.of("comparison","preferred","sequence"));
            out.put("id",-1).put("count",0).put("eta",0).put("value",0);
        }
        return out.put("ttlMs",Math.max(0,lifetime-age)/1000.);
    }

    private static void check(boolean ok) { if (!ok) throw bad("Malformed Studio snapshot"); }
    private static int count(ByteBuffer in,int max) {
        int n = Byte.toUnsignedInt(in.get());
        check(n<=max);
        return n;
    }
    private static int size(ByteBuffer in,int stride) {
        int n=in.getInt();
        check(n>=0 && n<=in.remaining()/stride);
        return n;
    }
    private static float number(ByteBuffer in,double low,double high) {
        float n=in.getFloat();
        check(n>=low-1e-5 && n<=high+1e-5);
        return n;
    }
    private static long identifier(ByteBuffer in,long min) {
        long n = in.getLong();
        check(n>=min && n<1L<<53);
        return n;
    }
    private static ObjectNode pose(ByteBuffer in, double extent) {
        return object().put("x",number(in,-extent,extent)).put("y",number(in,-extent,extent))
                .put("a",number(in,-1e6,1e6));
    }
    static ObjectNode decode(String encoded) {
        try {
            check(encoded.length()<=MAX_ENCODED);
            ByteBuffer in = ByteBuffer.wrap(Base64.getDecoder().decode(encoded));
            int magic=in.getInt();
            boolean v2=magic==0x41313032;
            check((v2 || magic==0x41313031) && in.limit()<=(v2?MAX_BYTES:2048));
            long stamp = identifier(in,1), until = in.getLong();
            int mode=count(in,4), flags=count(in,v2?127:63);
            boolean healthy=(flags&1)!=0, origin=(flags&2)!=0, map=(flags&16)!=0,
                    plan=(flags&32)!=0, omitted=(flags&64)!=0;
            check(map==(mode>=2) && (!origin || healthy));
            check(plan ? !omitted && origin && map && until>stamp && until-stamp<=110_000 : until==0);
            int pixels=v2?in.getInt():count(in,255), metric=v2?in.getInt():count(in,255);
            check(pixels>=0 && metric>=0 && (!v2 || metric<=pixels));
            var obj = object().put("stamp",stamp).put("ttl",plan ? until-stamp : 0)
                    .put("version",v2?2:1).put("mode",MODES[mode]).put("healthy",healthy)
                    .put("origin",origin).put("omitted",omitted)
                    .put("armed",(flags&4)!=0).put("applied",(flags&8)!=0)
                    .put("pixels",pixels).put("metric",metric)
                    .put("dx",number(in,-1.01,1.01)).put("dy",number(in,-1.01,1.01));
            StringBuilder status = new StringBuilder();
            for(int n=count(in,48);n>0;n--) status.append((char)in.get());
            check(status.toString().matches("[A-Z0-9_]+"));
            obj.put("status",status.toString()).put("id",-1);
            if (v2) {
                int guard=count(in,3), cameraUs=in.getInt();
                check(cameraUs>=-1 && cameraUs<=120000 && (guard==3 || cameraUs>=0));
                obj.put("guard",GUARDS[guard]);
                if (cameraUs>=0) obj.put("cameraMs",cameraUs/1000.);
                if (healthy) {
                    obj.put("epoch",identifier(in,0));
                    var p = pose(in,10000);
                    if (origin && map) obj.set("start",p);
                    else obj.set("odom",p.put("stamp",stamp));
                    obj.put("vx",number(in,-50,50)).put("vy",number(in,-50,50)).put("omega",number(in,-100,100));
                }
            }
            var balls = obj.putArray("balls");
            var blocks = obj.putArray("blocks");
            var path = obj.putArray("path");
            var ids = new HashSet<Long>();
            if (map) {
                obj.put("w",number(in,2,20)).put("h",number(in,2,12))
                    .put("length",number(in,.60,1.4)).put("width",number(in,.60,1.4))
                    .put("pad",number(in,.08,.60)).put("offset",number(in,.10,2.5))
                    .put("ms",number(in,0,60_000)).put("capacity",count(in,16));
                if (origin && !v2) obj.set("start",pose(in,50));
                for (int n=v2?size(in,24):count(in,255);n>0;n--) {
                    long id=identifier(in,1);
                    check(ids.add(id));
                    var ball=balls.addObject().put("id",id).put("x",number(in,0,20)).put("y",number(in,0,12));
                    if (v2) ball.put("confidence",number(in,0,1)).put("sigma",number(in,0,.15));
                }
                for(int n=count(in,44);n>0;n--) blocks.addObject().put("x",number(in,-50,50))
                    .put("y",number(in,-50,50)).put("r",number(in,0,13)).put("dynamic",count(in,1)==1);
                check(!omitted || (balls.isEmpty() && blocks.isEmpty()));
            }
            if (plan) {
                long id=identifier(in,1);
                check(ids.contains(id));
                obj.put("id",id).put("count",count(in,16))
                    .put("eta",number(in,0,10000)).put("value",number(in,0,1000));
                int len = Short.toUnsignedInt(in.getShort());
                check(len>=2 && len<=128);
                for(int i=0;i<len;i++) path.addArray().add(number(in,0,20)).add(number(in,0,12));
                if (v2) readReview(in,obj,id);
            }
            check(!in.hasRemaining());
            return obj;
        } catch (BufferUnderflowException invalid) {
            throw bad("Truncated Studio snapshot");
        }
    }

    private static void readReview(ByteBuffer in, ObjectNode obj, long winner) {
        long sequence=identifier(in,0), preferred=identifier(in,-1);
        obj.put("sequence",sequence).put("preferred",preferred);
        var seen=new HashSet<Long>();
        var members=new HashSet<Long>();
        double winnerRank=obj.get("value").asDouble()*(winner==preferred ? 1.12 : 1);
        var rows=obj.putArray("comparison");
        for (int n=size(in,22);n>0;n--) {
            long id=identifier(in,1);
            int count=count(in,16), code=count(in,VERDICTS.length-1);
            float length=number(in,0,10000), eta=number(in,0,10000), rank=number(in,0,1000);
            boolean rejected=code>=8;
            check(seen.add(id) && (rejected ? count==0 : count>0 && count<=obj.path("capacity").intValue()));
            check(code==1 ? eta>0 && rank>0 : length==0 && eta==0);
            check(!rejected || rank==0);
            if(code==1 || code==2) check(rank<=winnerRank+.0001);
            if (id==winner) {
                check(code==1 && count==obj.get("count").intValue() && eta==obj.get("eta").floatValue()
                      && Math.abs(rank-winnerRank)<.0001);
            }
            var group=rows.addObject().put("id",id).put("count",count).put("status",VERDICTS[code])
                .put("eta",eta).put("length",length).put("rank",rank).putArray("members");
            if(!rejected) {
                group.add(id);
                for(int j=1;j<count;j++) {
                    long peer=identifier(in,1);
                    for(var prior:group) check(prior.longValue()!=peer);
                    members.add(peer);
                    group.add(peer);
                }
            }
        }
        check(seen.contains(winner) && seen.containsAll(members));
    }
}
