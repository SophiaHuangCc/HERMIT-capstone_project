#ifndef UTIL_HPP
#define UTIL_HPP
#include <rclcpp/rclcpp.hpp>
#include <vector>
#include <algorithm> 
#include <cmath>
#include <fstream>



using namespace std;

typedef std::tuple<double, double, double> pt; 

// Helper functions for element access
constexpr double& x(pt& p) { return std::get<0>(p); }
constexpr double& y(pt& p) { return std::get<1>(p); }
constexpr double& z(pt& p) { return std::get<2>(p); }


vector<pt> bezierCurve3D(
    pt P0, pt P1, pt P2, pt P3, int num_points)
{
    vector<pt> waypoints;

    if (abs(x(P0)-x(P3)) < 1e-10 && 
        abs(y(P0)-y(P3)) < 1e-10 && 
        abs(z(P0)-z(P3)) < 1e-10 ){
        for (int i = 0; i < num_points; ++i){
            waypoints.push_back(P3); 
        }
        return waypoints; 
    }
    
    for (int i = 0; i < num_points; i++) {
        double t = static_cast<double>(i) / (num_points - 1);
        
        double Bx = pow(1 - t, 3) * x(P0) +
                    3 * pow(1 - t, 2) * t * x(P1) +
                    3 * (1 - t) * pow(t, 2) * x(P2) +
                    pow(t, 3) * x(P3);

        double By = pow(1 - t, 3) * y(P0) +
                    3 * pow(1 - t, 2) * t * y(P1) +
                    3 * (1 - t) * pow(t, 2) * y(P2) +
                    pow(t, 3) * y(P3);

        double Bz = pow(1 - t, 3) * z(P0) +
                    3 * pow(1 - t, 2) * t * z(P1) +
                    3 * (1 - t) * pow(t, 2) * z(P2) +
                    pow(t, 3) * z(P3);

        waypoints.push_back({Bx, By, Bz});
    }
    return waypoints;
}


std::vector<pt> linearTrajectory(
    pt start,pt end, int total_points) {
    
    // if (total_points < 2) {
    //     throw std::invalid_argument("Total points must be at least 2 to define a trajectory.");
    // }
    
    std::vector<pt> trajectory;
    
    for (int i = 0; i < total_points; ++i) {
        double t = static_cast<double>(i) / (total_points - 1);
        double Lx = x(start) + t * (x(end) - x(start));
        double Ly = y(start) + t * (y(end) - y(start));
        double Lz = z(start) + t * (z(end) - z(start));
        trajectory.push_back({Lx, Ly, Lz});
    }
    
    return trajectory;
}


pt moveUp(pt p, double dist){
    pt rst = {x(p), y(p), z(p) + dist}; 
    return rst; 
}

constexpr double deg_to_rad(double degrees) {
    return degrees * M_PI / 180.0;
}

void appendToCSV(const std::string& filename, std::vector<int> jointAngles) {
    // Open file in append mode
    std::ofstream file(filename, std::ios::app);

    if (file.is_open()) {
        for (int i = 0; i < 9; ++i) {
            file << jointAngles[i];
            if (i != 8) {  // Avoid adding a comma after the last number
                file << ",";
            }
        }
        file << "\n"; // Newline after the row
        file.close();
    } 
}


int radToCMD(double radians) {
    return (int)(radians * (180.0 / M_PI) + 135); // Pi value approximation
}


double dist_to_target(std::vector<pt> from, std::vector<pt> to){
    double sum = 0.0;
    for (size_t i = 0; i < std::min(to.size(), from.size()); ++i) {
        double dx = x(from[i]) - x(to[i]);
        double dy = y(from[i]) - y(to[i]);
        double dz = z(from[i]) - z(to[i]);
        sum += sqrt(dx * dx + dy * dy + dz * dz);
    }
    return sum;
}

#endif // UTIL_HPP