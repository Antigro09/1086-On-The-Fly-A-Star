package pathplanning.dashboard;

import static pathplanning.dashboard.JsonSupport.*;
import java.nio.ByteBuffer;
import java.util.Base64;
import java.util.HashSet;
import java.util.concurrent.atomic.AtomicLong;

/** Standalone and kitbot builds both run the direct, detour and rejected-input contracts. */
final class StudioSuite {
    private StudioSuite() {}
    static void check(boolean ok, String message) { if(!ok) throw new AssertionError(message); }
    static void rejects(Runnable r) {
        try { r.run(); throw new AssertionError("Expected rejection"); }
        catch (IllegalArgumentException expected) { /* strict input */ }
    }
    static void run() throws Exception {
        var s = new StudioPlanner();
        var field=object(MAPPER.readTree("""
              {"w":7,"h":4,"length":0.811,"width":0.811,"pad":0.10,"offset":0.91,
               "auto":false,"capacity":4,"start":{"x":1,"y":2},"goal":{"x":6,"y":2},
               "blocks":[],"balls":[]}
              """),"test field");
        var direct = s.solve(field);
        check(direct.get("trace").isEmpty() && direct.get("length").asDouble()==5,"no grid on a direct connection");
        var block = field.withArray("blocks").addObject().put("x",3.5).put("y",2).put("r",.2);
        var detour = s.solve(field);
        var indices = new HashSet<Integer>();
        for(var cell:detour.withArray("trace")){
            int i=cell.intValue();
            check(i>=0&&i<70*40&&indices.add(i),"one bounded expansion per cell");
        }
        check(!indices.isEmpty() && detour.get("length").asDouble()>5,"expanded a detour");
        check(s.solve(field).get("trace").equals(detour.get("trace")),"deterministic expansion order");
        check(detour.get("motion").get("curves").size()>=2,"real cubic detour");
        check(detour.get("motion").get("samples").size()>4,"timed trajectory");
        check(!detour.get("motion").get("executable").booleanValue(),"no remote drive");
        var season=field.deepCopy();
        var settings=object(s.info().get("rebuilt"),"drive configuration");
        season.set("model",settings);
        object(season.get("goal"),"goal").put("a",1.7);
        var multi=s.solve(season).get("motion");
        var states=multi.withArray("samples");
        check(Math.abs(states.get(states.size()-1).get("heading_rad").asDouble()-1.7)<1e-7,"goal yaw retained");
        check(states.get(states.size()-1).get("speed_mps").asDouble()==0,"final stop");
        object(settings.get("translation"),"xy").put("p",0);
        var noP=s.solve(season).get("motion");
        check(multi.get("samples").equals(noP.get("samples")),"gains have no effect on reference");
        check(!multi.get("feedback").equals(noP.get("feedback")),"gains affect response");
        settings.put("maxSpeed",.25);
        check(s.solve(season).get("motion").get("duration_s").asDouble()>20,"speed retiming");
        rejects(()->s.solve(season.deepCopy().set("model",settings.deepCopy().put("friction",0))));
        rejects(()->s.solve(season.deepCopy().set("model",settings.deepCopy().put("mass",-1))));
        rejects(()->s.solve(season.deepCopy().set("model",settings.deepCopy().put("voltage",24))));
        block.put("r",1.5);
        check(s.solve(field).get("path").isEmpty(),"no route through wall");
        block.put("r",.25).put("x",1);
        check(s.solve(field).get("status").asText().equals("UNSAFE_START"),"start collision");
        block.put("x",6);
        check(s.solve(field).get("status").asText().equals("UNSAFE_GOAL"),"end collision");
        rejects(()->s.solve(field.deepCopy().put("w",100)));
        rejects(()->s.solve(field.deepCopy().put("pad",-.1)));
        field.withArray("blocks").removeAll();
        field.put("auto",true);
        for(double[] xy : new double[][]{{2.7,2},{4.4,2},{4.4,1.8},{4.4,2.2},{4.6,2}})
            field.withArray("balls").addObject().put("x",xy[0]).put("y",xy[1]);
        if(s.enabled()){
            var ranked = s.solve(field);
            check(ranked.get("count").intValue()>=3,"a cluster can beat a nearer single");
            check(ranked.withArray("comparison").size()==5,"one diagnostic per ball");
            boolean chosen=false, pruned=false;
            for(var row:ranked.withArray("comparison")){
                if(row.get("id").equals(ranked.get("id"))){
                    chosen = row.get("status").asText().equals("CHECKED")
                        && row.get("rate").equals(ranked.get("value"));
                }
                if(row.get("status").asText().equals("BOUND")) {
                    pruned = true;
                    check(row.get("rate").asDouble()<=ranked.get("value").asDouble(),"lower travel bound");
                }
            }
            check(chosen&&pruned,"checked winner and documented skipped candidates");
            check(s.solve(field.put("capacity",1)).get("id").longValue()==1,"capacity-one selects single");
        }else rejects(()->s.solve(field));
        var clock=new AtomicLong(1_000_000);
        var feed=new StudioFeed(clock::get);
        var buf=ByteBuffer.allocate(39);
        buf.putInt(0x41313031).putLong(33).putLong(0).putInt(0).putFloat(0).putFloat(0)
            .put((byte)6).put("PIXELS".getBytes(java.nio.charset.StandardCharsets.US_ASCII));
        var event=object().put("packet",Base64.getEncoder().encodeToString(buf.array())).put("ageUs",20_000);
        feed.ingest(event);
        check(feed.get().get("mode").asText().equals("TRACK"),"tagless tracking mode");
        rejects(()->feed.ingest(event));
        clock.addAndGet(230_000_000);
        check(!feed.get().get("connected").asBoolean(),"stale feed cleared");
        rejects(()->StudioFeed.decode("AAA="));
        rejects(()->feed.ingest(event.deepCopy().put("ageUs",-1)));
        System.out.println("StudioSuite PASS, automatic kitbot selector = "+s.enabled());
    }
}
