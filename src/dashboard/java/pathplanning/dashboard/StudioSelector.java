package pathplanning.dashboard;

import java.util.List;
import org.frcworldstate.core.Geometry.*;
import org.frcworldstate.core.PlannerBackend;
import org.frcworldstate.core.PlannerBackend.*;
import pathplanning.backend.AStarPlannerBackend;
import pathplanning.motion.SwerveModel;
import pathplanning.motion.SwerveTrajectory;

/** Optional controller-independent objective selector supplied by the practice project. */
public interface StudioSelector {
    record Field(Bounds bounds, Footprint footprint, Pose2 start, List<Obstacle> obstacles,
                 double clearance, double standoff, int capacity, List<Vec2> fuel,SwerveModel model) {}
    record Comparison(long id,int count,String status,double length,double eta,double rate) {}
    record Decision(String status, long target, int count, double value, double eta,
                    List<Pose2> path, int solves, List<Comparison> comparison,SwerveTrajectory trajectory) {}
    default void warmUp() {}
    AStarPlannerBackend.Options options(Field field);
    Decision choose(Field field, PlannerBackend planner, long budgetNanos);
}
