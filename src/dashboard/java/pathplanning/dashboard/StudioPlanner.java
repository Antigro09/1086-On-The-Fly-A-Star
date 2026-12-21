package pathplanning.dashboard;

import static pathplanning.dashboard.JsonSupport.*;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.node.ArrayNode;
import com.fasterxml.jackson.databind.node.ObjectNode;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.ServiceLoader;
import org.frcworldstate.core.Geometry.*;
import org.frcworldstate.core.PlannerBackend;
import org.frcworldstate.core.PlannerBackend.*;
import pathplanning.backend.AStarPlannerBackend;
import pathplanning.motion.SwerveModel;
import pathplanning.dashboard.StudioSelector.*;

/** Independent, stateless solves. A slow browser never stalls a control or sensor thread. */
final class StudioPlanner {
    private static final long DESKTOP_BUDGET = 140_000_000L;
    private static final FieldIdentity LOCAL = new FieldIdentity("practice","measured-home","local-nwu-v1");
    private final StudioSelector selector = ServiceLoader.load(StudioSelector.class).findFirst().orElse(null);

    void warmUp() { if(selector!=null)selector.warmUp(); }
    boolean enabled() { return selector != null; }

    ObjectNode info() {
        var info=object().put("studio",2).put("monitor",2).put("kitbot",enabled());
        info.set("rebuilt",MAPPER.valueToTree(SwerveModel.rebuilt()));
        info.set("practice",MAPPER.valueToTree(SwerveModel.practice()));
        return info;
    }

    private static Vec2 xy(JsonNode node, Bounds b) {
        return new Vec2(number(node,"x",0,b.maxXM()),number(node,"y",0,b.maxYM()));
    }

    ObjectNode solve(JsonNode in) {
        Bounds b = new Bounds(0,0,number(in,"w",2,20),number(in,"h",2,12));
        Footprint body = new Footprint(number(in,"length",.6,1.4),number(in,"width",.6,1.4));
        double clearance = number(in,"pad",.08,.60);
        double standoff = number(in,"offset",body.boundingRadiusM()+clearance+.10,2.5);
        var start = required(in,"start");
        var pose = new Pose2(xy(start,b),optionalNumber(start,"a",0,-Math.PI,Math.PI));
        var blocks = new ArrayList<Obstacle>();
        for (JsonNode item : list(in,"blocks",32))
            blocks.add(new Obstacle("block-"+blocks.size(),xy(item,b),number(item,"r",.04,3),0,1_000_000,false));
        var balls = new ArrayList<Vec2>();
        for (JsonNode item : list(in,"balls",12)) {
            Vec2 ball = xy(item,b);
            for (Vec2 other : balls) if (other.subtract(ball).norm()<.10) throw bad("Separate duplicate ball centers by 10 cm.");
            balls.add(ball);
        }
        SwerveModel model=in.has("model") ? StudioMotion.parse(required(in,"model")) : SwerveModel.practice();
        var field = new Field(b,body,pose,List.copyOf(blocks),clearance,standoff,
                (int)integer(in,"capacity",1,12),List.copyOf(balls),model);
        boolean auto = optionalBoolean(in,"auto",false);
        if (auto && selector == null) throw bad("Build with the kitbot selector to use automatic target selection.");
        var options = selector == null
            ? new AStarPlannerBackend.Options(.10,clearance+.04,30_000,6_000,15_000,true)
            : selector.options(field);
        var traces = new HashMap<String, ArrayNode>();
        PlannerBackend traced = request -> {
            var trace = array();
            traces.put(request.taskId(),trace);
            var backend = new AStarPlannerBackend(options,System::nanoTime,() -> 1L,trace::add);
            return backend.plan(request);
        };
        long started = System.nanoTime();
        Decision outcome;
        if (auto) {
            outcome = selector.choose(field,traced,DESKTOP_BUDGET);
        } else {
            var target = required(in,"goal");
            var goal = new Pose2(xy(target,b),optionalNumber(target,"a",0,-Math.PI,Math.PI));
            var request = new Request("studio-1","manual",1,1,1,LOCAL,pose,
                new Velocity2(new Vec2(0,0),0),new Goal(goal,.065,.10,.08),body,
                new Constraints(model.maxSpeed(),model.maxAcceleration(),model.maxOmega()),b,blocks,1,110001,new SearchBudget(started,DESKTOP_BUDGET),() -> false);
            var result = traced.plan(request);
            String status = result.status().name();
            if (result.detail().startsWith("UNSAFE_START:")) status = "UNSAFE_START";
            if (result.detail().startsWith("UNSAFE_GOAL:")) status = "UNSAFE_GOAL";
            var points = result.path()==null ? List.<Pose2>of() : result.path().points();
            var t = result.status()==Status.SUCCESS
                    ? AStarPlannerBackend.timeRoute(request,points,options,model,model.maxSpeed()<=.35) : null;
            if (t==null && result.status()==Status.SUCCESS) {
                status = request.budget().expired(System.nanoTime()) ? "TIMEOUT" : "NO_TRAJECTORY";
            }
            outcome = new Decision(status,-1,0,0,t==null?0:t.duration(),points,1,List.of(),t);
        }
        var reply = object().put("status",outcome.status()).put("ms",(System.nanoTime()-started)/1e6)
                .put("id",outcome.target()).put("count",outcome.count()).put("eta",outcome.eta())
                .put("value",outcome.value()).put("solves",outcome.solves()).put("cell",options.gridResolutionM())
                .put("cols",(int)Math.ceil(b.maxXM()/options.gridResolutionM()))
                .put("radius",body.boundingRadiusM()+options.clearanceM());
        ArrayNode comparisons = reply.putArray("comparison");
        for (var c : outcome.comparison()) {
            comparisons.addObject().put("id",c.id()).put("count",c.count()).put("status",c.status())
                .put("length",c.length()).put("eta",c.eta()).put("rate",c.rate());
        }
        // Only show cells from the selected search. Never merge competing routes.
        reply.set("trace",traces.getOrDefault(auto ? "approach-"+outcome.target() : "manual",array()));
        ArrayNode points = reply.putArray("path");
        double length = 0;
        Vec2 prev = null;
        for (Pose2 point : outcome.path()) {
            Vec2 position = point.position();
            if (prev!=null) length += position.subtract(prev).norm();
            points.addArray().add(position.x()).add(position.y());
            prev=position;
        }
        reply.put("seedLength",length);
        if (outcome.trajectory()==null) return reply.put("length",0);
        reply.set("motion",StudioMotion.encode(outcome.trajectory(),field));
        return reply.put("length",outcome.trajectory().curve().lengthM());
    }
}
