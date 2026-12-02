from src.planners.coarse_to_fine import CoarseToFinePlanner
from src.planners.hybrid_astar import HybridAStarPlanner
from src.planners.reeds_shepp import ReedsSheppPlanner
from src.planners.rrt_star import RRTStarPlanner

PLANNERS = {
    "hybrid_astar": HybridAStarPlanner,
    "hybrid_astar_c2f": CoarseToFinePlanner,  # coarse Hybrid A* first, fine on failure
    "rrt_star": RRTStarPlanner,
    "reeds_shepp": ReedsSheppPlanner,  # baseline: one RS curve, no search
}

__all__ = ["CoarseToFinePlanner", "HybridAStarPlanner", "RRTStarPlanner", "ReedsSheppPlanner", "PLANNERS"]
