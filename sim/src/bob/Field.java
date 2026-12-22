package bob;

import java.util.ArrayList;
import java.util.List;
import static java.lang.Math.*;
import org.firstinspires.ftc.teamcode.pollen.PollenHiveRoute;
import static org.firstinspires.ftc.teamcode.pollen.PollenFieldGeometry.*;

/** Floor obstacles from docs/POLLEN_FIELD_LAYOUT.md, in inches. The cells
 * hang above Bob. Only the frame's two foot bars block driving beneath it. */
final class Field {
    static final double WALL_IN = END_WALL_INCHES, START_Y = WALL_IN - ROBOT_HALF_INCHES;
    /** The lowered drainer holds the chassis front this far off the wall at a flower. Near the median of 15
     * recorded AUTO pickups, December 12 (6.5 to 9.9 in). PollenRoutePlan still assumes 5.1. */
    static final double DRAINER_REACH_IN = 8.5;
    /** Pollen stacks: red scoring wall, red side wall, blue audience wall, blue side wall. */
    static final double[][] FLOWERS = {{-23.44, -68.01}, {-68.01, 23.44}, {23.44, 68.01}, {68.01, -23.44}};
    /** Red's garden pollen. Blue's are the same after a half turn. */
    static final double[] GARDEN_POLLEN_X = {-69.31, -66.42, -63.53, -60.64};
    static final double GARDEN_POLLEN_Y = 69.3;

    // AUTO routes use forward and left in inches from the wall start.
    // Show the nominal route as a reference. Blue rotates the entire map.
    static List<Json.Raw> autoPath(int start) {
        boolean secondary = start == Setup.SECONDARY;
        var red = Setup.standard('R', 0).starting(start);
        var route = new PollenHiveRoute(secondary ? PollenHiveRoute.Plan.SECONDARY : PollenHiveRoute.Plan.PRIMARY);
        int away = secondary ? -1 : 1;
        var points = new ArrayList<Json.Raw>();
        points.add(Json.numbers(red.startX(), red.startY()));
        for (var leg : new PollenHiveRoute.Node[][]{route.toShot(), route.collectionPark()}) {
            for (var node : leg) {
                points.add(Json.numbers(red.startX()-away*node.y, red.startY()-away*node.x));
            }
        }
        return points;
    }

    /** Red's tape zones: left, right, top, bottom. Blue's are the same after a half turn. */
    static final double[] LOADING_ZONE = {-70.101, -59.101, -46.599, -23.907};
    static final double[] GARDEN = {-70.101, -47.409, 68.101, 70.101};

    /** PARK needs part of the robot in our loading zone. Count it once a corner of the chassis is in. */
    static boolean parked(double x, double y, double heading, int side) {
        for (int i : new int[]{-1, 1}) for (int j : new int[]{-1, 1}) {
            double right = i*ROBOT_HALF_INCHES, ahead = j*ROBOT_HALF_INCHES;
            double cornerX = side*(x + right*Setup.cs(heading) + ahead*Setup.sn(heading));
            double cornerY = side*(y + right*Setup.sn(heading) - ahead*Setup.cs(heading));
            if (cornerX > LOADING_ZONE[0] && cornerX < LOADING_ZONE[1]
                    && cornerY > LOADING_ZONE[2] && cornerY < LOADING_ZONE[3]) return true;
        }
        return false;
    }

    record Obstacle(double left, double right, double top, double bottom, double height) {
        boolean overlaps(double x, double y, double half) {
            return x > left-half && x < right+half && y > top-half && y < bottom+half;
        }

        Json.Raw json() { return Json.numbers(left, right, top, bottom, height); }
    }

    static final List<Obstacle> obstacles = List.of(
        new Obstacle(-24.73, -22.75, -19.47, 19.47, 2.15),
        new Obstacle(22.75, 24.73, -19.47, 19.47, 2.15),
        new Obstacle(-26.727, SCORING_FLOWER_INBOARD_X_INCHES, -71.794, -65.630, 22.78),
        new Obstacle(-71.794, -65.630, 20.058, 26.727, 22.78),
        new Obstacle(-SCORING_FLOWER_INBOARD_X_INCHES, 26.727, 65.630, 71.794, 22.78),
        new Obstacle(65.630, 71.794, -26.727, SCORING_FLOWER_INBOARD_X_INCHES, 22.78)
    );

    static boolean clear(double x, double y, double heading) {
        double half = Drive.extent(heading);
        if (max(abs(x),abs(y))+half > END_WALL_INCHES+1e-9) return false;
        for (var obstacle : obstacles) if (obstacle.overlaps(x,y,half)) return false;
        return true;
    }

    static void move(World w, double x, double y) {
        // Expand each obstacle by the rotated chassis bounding box. Push
        // outward along the shortest axis and retain motion along the face.
        double half = Drive.extent(w.h);
        double wall = END_WALL_INCHES-half;
        x = Setup.clamp(x,-wall,wall);
        y = Setup.clamp(y,-wall,wall);
        if (abs(x)>=wall) w.vx=0;
        if (abs(y)>=wall) w.vy=0;
        if (w.robot != null && w.robot.down) {
            // The drainer meets the wall or flower first and holds the chassis off it.
            double reach = ROBOT_HALF_INCHES+DRAINER_REACH_IN;
            double tipX = x+reach*Setup.sn(w.h), tipY = y-reach*Setup.cs(w.h);
            double backX = Setup.clamp(tipX,-END_WALL_INCHES,END_WALL_INCHES)-tipX;
            double backY = Setup.clamp(tipY,-END_WALL_INCHES,END_WALL_INCHES)-tipY;
            if (backX != 0) w.vx=0;
            if (backY != 0) w.vy=0;
            x+=backX;
            y+=backY;
        }
        for (var obstacle : obstacles) {
            if (!obstacle.overlaps(x,y,half)) continue;
            double left = obstacle.left-half, right = obstacle.right+half;
            double top = obstacle.top-half, bottom = obstacle.bottom+half;
            double edgeX = x-left < right-x ? left : right;
            double edgeY = y-top < bottom-y ? top : bottom;
            if (abs(edgeX-x)<abs(edgeY-y)) {
                x=edgeX;
                w.vx=0;
            } else {
                y=edgeY;
                w.vy=0;
            }
        }
        w.x=x;
        w.y=y;
    }
}
