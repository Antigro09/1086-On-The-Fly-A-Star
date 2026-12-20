package pathplanning.dashboard;

import static pathplanning.dashboard.JsonSupport.*;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.node.ObjectNode;
import java.nio.BufferUnderflowException;
import java.nio.ByteBuffer;
import java.util.Base64;
import java.util.function.LongSupplier;

/** Display only, never used as a source of planner inputs. Mirrors Kitbot StudioWire v1. */
final class StudioFeed {
    private static final String[] MODES = {"TRACK","MANUAL","SHADOW","ASSIST","AUTO"};
    private static final long FRESH_US = 250_000;
    private final LongSupplier clock;
    private long received, sent, bridgeAge, lifetime;
    private ObjectNode last;

    StudioFeed(LongSupplier nanoTime) { clock = nanoTime; }

    synchronized ObjectNode ingest(JsonNode input) {
        if (optionalBoolean(input,"clear",false)) { last=null; return object().put("accepted",true); }
        long age = integer(input,"ageUs",0,FRESH_US);
        var data = decode(text(input,"packet",2750));
        long stamp = data.get("stamp").longValue();
        long now = clock.getAsLong();
        if (last!=null && now-received < FRESH_US*1000L && stamp<=sent)
            throw bad("Stale or duplicate robot snapshot");
        last=data;
        received=now;
        bridgeAge=age;
        sent=stamp;
        lifetime=data.get("ttl").longValue();
        return object().put("accepted",true);
    }

    synchronized ObjectNode get() {
        long age = bridgeAge + Math.max(0,(clock.getAsLong()-received)/1000);
        if (last==null || age>=FRESH_US) return object().put("connected",false);
        var out = last.deepCopy().put("ageMs",age/1000.).put("connected",true);
        if (age>=lifetime) {
            if (lifetime>0) out.put("expired",true);
            out.putArray("path");
            out.put("id",-1).put("count",0).put("eta",0).put("value",0);
        }
        return out.put("ttlMs",Math.max(0,lifetime-age)/1000.);
    }

    private static void check(boolean ok) { if (!ok) throw bad("Malformed StudioV1 snapshot"); }
    private static int count(ByteBuffer in,int max) {
        int n = Byte.toUnsignedInt(in.get());
        check(n<=max);
        return n;
    }
    private static float number(ByteBuffer in,double low,double high) {
        float n=in.getFloat();
        check(n>=low-1e-5 && n<=high+1e-5);
        return n;
    }
    private static long id(ByteBuffer in) {
        long n = in.getLong();
        check(n>=1 && n<1L<<53);
        return n;
    }
    static ObjectNode decode(String encoded) {
        try {
            ByteBuffer in = ByteBuffer.wrap(Base64.getDecoder().decode(encoded));
            check(in.remaining()<=2048 && in.getInt()==0x41313031);
            long stamp = id(in), until = in.getLong();
            int mode=count(in,4), flags=count(in,63);
            boolean origin=(flags&2)!=0, map=(flags&16)!=0, plan=(flags&32)!=0;
            check(map==(mode>=2) && (!origin || (flags&1)!=0));
            check(plan ? origin && map && until>stamp && until-stamp<=110_000 : until==0);
            var obj = object().put("stamp",stamp).put("ttl",plan ? until-stamp : 0)
                    .put("mode",MODES[mode]).put("healthy",(flags&1)!=0)
                    .put("armed",(flags&4)!=0).put("applied",(flags&8)!=0)
                    .put("pixels",count(in,16)).put("metric",count(in,16))
                    .put("dx",number(in,-1.01,1.01)).put("dy",number(in,-1.01,1.01));
            StringBuilder status = new StringBuilder();
            for(int n=count(in,48);n>0;n--) status.append((char)in.get());
            check(status.toString().matches("[A-Z0-9_]+"));
            obj.put("status",status.toString()).put("id",-1);
            var balls = obj.putArray("balls");
            var blocks = obj.putArray("blocks");
            var path = obj.putArray("path");
            if (map) {
                obj.put("w",number(in,2,20)).put("h",number(in,2,12))
                    .put("length",number(in,.60,1.4)).put("width",number(in,.60,1.4))
                    .put("pad",number(in,.08,.60)).put("offset",number(in,.10,2.5))
                    .put("ms",number(in,0,60_000)).put("capacity",count(in,16));
                if (origin) obj.putObject("start").put("x",number(in,-50,50)).put("y",number(in,-50,50))
                        .put("a",number(in,-1e6,1e6));
                for(int n=count(in,16);n>0;n--) balls.addObject().put("id",id(in))
                    .put("x",number(in,0,20)).put("y",number(in,0,12));
                for(int n=count(in,44);n>0;n--) blocks.addObject().put("x",number(in,-50,50))
                    .put("y",number(in,-50,50)).put("r",number(in,0,13)).put("dynamic",count(in,1)==1);
            }
            if (plan) {
                obj.put("id",id(in)).put("count",count(in,16))
                    .put("eta",number(in,0,10000)).put("value",number(in,0,1000));
                int len = Short.toUnsignedInt(in.getShort());
                check(len>=2 && len<=128);
                for(int i=0;i<len;i++) path.addArray().add(number(in,0,20)).add(number(in,0,12));
            }
            check(!in.hasRemaining());
            return obj;
        } catch (BufferUnderflowException invalid) {
            throw bad("Truncated StudioV1 snapshot");
        }
    }
}
