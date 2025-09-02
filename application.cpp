#include "application.h"

#include <iostream>
#include <limits>
#include <map>
#include <queue>  // priority_queue
#include <set>
#include <stack>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "dist.h"
#include "graph.h"
#include "json.hpp"
using json = nlohmann::json;

using namespace std;

double INF = numeric_limits<double>::max();

void buildGraph(istream& input, graph<long long, double>& g,
                vector<BuildingInfo>& buildings) {
  json data;
  input >> data;

  const auto& waypointList = data["waypoints"];
  if (!waypointList.is_array()) {
    return;
  }

  unordered_map<long long, size_t> nodeIdToIndex;

  for (size_t i = 0; i < waypointList.size(); ++i) {
    const auto& waypoint = waypointList[i];
    if (waypoint.count("id") && waypoint.count("lat") &&
        waypoint.count("lon")) {
      long long id = waypoint["id"];
      nodeIdToIndex[id] = i;
      g.addVertex(id);
    }
  }

  // Process footways and add edges
  const auto& footways = data["footways"];
  if (footways.is_array()) {
    for (const auto& footway : footways) {
      if (footway.is_array()) {
        for (size_t i = 0; i < footway.size() - 1; ++i) {
          long long firstNode = footway[i];
          long long secondNode = footway[i + 1];

          if (nodeIdToIndex.find(firstNode) != nodeIdToIndex.end() &&
              nodeIdToIndex.find(secondNode) != nodeIdToIndex.end()) {
            size_t firstIndex = nodeIdToIndex[firstNode];
            size_t secondIndex = nodeIdToIndex[secondNode];
            Coordinates coord1(waypointList[firstIndex]["lat"],
                               waypointList[firstIndex]["lon"]);
            Coordinates coord2(waypointList[secondIndex]["lat"],
                               waypointList[secondIndex]["lon"]);

            double distance = distBetween2Points(coord1, coord2);
            g.addEdge(firstNode, secondNode, distance);
            g.addEdge(secondNode, firstNode, distance);
          }
        }
      }
    }
  }

  // Process buildings and add edges to waypoints
  const auto& buildingList = data["buildings"];
  if (buildingList.is_array()) {
    for (const auto& building : buildingList) {
      if (building.count("id") && building.count("lat") &&
          building.count("lon")) {
        long long buildingId = building["id"];
        double buildingLat = building["lat"];
        double buildingLon = building["lon"];
        string buildingName = building["name"];
        string buildingAbbr = building["abbr"];

        g.addVertex(buildingId);

        Coordinates buildingCoord(buildingLat, buildingLon);
        BuildingInfo buildingInfo(buildingId, buildingCoord, buildingName,
                                  buildingAbbr);
        buildings.push_back(buildingInfo);

        for (const auto& waypoint : waypointList) {
          if (waypoint.count("id") && waypoint.count("lat") &&
              waypoint.count("lon")) {
            long long waypointId = waypoint["id"];
            double waypointLat = waypoint["lat"];
            double waypointLon = waypoint["lon"];

            Coordinates waypointCoord(waypointLat, waypointLon);
            double distance = distBetween2Points(buildingCoord, waypointCoord);

            if (distance <= 0.036) {
              g.addEdge(buildingId, waypointId, distance);
              g.addEdge(waypointId, buildingId, distance);
            }
          }
        }
      }
    }
  }
}

BuildingInfo getBuildingInfo(const vector<BuildingInfo>& buildings,
                             const string& query) {
  for (const BuildingInfo& building : buildings) {
    if (building.abbr == query) {
      return building;
    } else if (building.name.find(query) != string::npos) {
      return building;
    }
  }
  BuildingInfo fail;
  fail.id = -1;
  return fail;
}

BuildingInfo getClosestBuilding(const vector<BuildingInfo>& buildings,
                                Coordinates c) {
  double minDestDist = INF;
  BuildingInfo ret = buildings.at(0);
  for (const BuildingInfo& building : buildings) {
    double dist = distBetween2Points(building.location, c);
    if (dist < minDestDist) {
      minDestDist = dist;
      ret = building;
    }
  }
  return ret;
}

class prioritize {
 public:
  bool operator()(const pair<double, long long>& p1,
                  const pair<double, long long>& p2) const {
    return p1.first > p2.first;
  }
};

vector<long long> dijkstra(const graph<long long, double>& G, long long start,
                           long long target,
                           const set<long long>& ignoreNodes) {
  priority_queue<pair<double, long long>, vector<pair<double, long long>>,
                 prioritize>
      pq;
  unordered_map<long long, double> distances;
  unordered_map<long long, long long> parents;

  for (auto& vertex : G.getVertices()) {
    distances[vertex] = INF;
  }

  distances[start] = 0;
  pq.push({0, start});

  while (!pq.empty()) {
    double currentDistance = pq.top().first;
    long long currentVertex = pq.top().second;
    pq.pop();

    if (currentVertex == target) {
      break;
    }

    for (const auto& neighbor : G.neighbors(currentVertex)) {
      if (ignoreNodes.count(neighbor) && neighbor != start &&
          neighbor != target) {
        continue;
      }

      double edgeWeight;
      if (G.getWeight(currentVertex, neighbor, edgeWeight)) {
        double newDistance = currentDistance + edgeWeight;
        if (newDistance < distances[neighbor]) {
          distances[neighbor] = newDistance;
          parents[neighbor] = currentVertex;
          pq.push({newDistance, neighbor});
        }
      }
    }
  }

  vector<long long> path;
  if (distances[target] == INF) {
    return {};
  }

  for (long long v = target; v != start; v = parents[v]) {
    path.push_back(v);
  }
  path.push_back(start);
  reverse(path.begin(), path.end());

  return path;
}

double pathLength(const graph<long long, double>& G,
                  const vector<long long>& path) {
  double length = 0.0;
  double weight;
  for (size_t i = 0; i + 1 < path.size(); i++) {
    bool res = G.getWeight(path.at(i), path.at(i + 1), weight);
    if (!res) {
      return -1;
    }
    length += weight;
  }
  return length;
}

void outputPath(const vector<long long>& path) {
  for (size_t i = 0; i < path.size(); i++) {
    cout << path.at(i);
    if (i != path.size() - 1) {
      cout << "->";
    }
  }
  cout << endl;
}

void application(const vector<BuildingInfo>& buildings,
                 const graph<long long, double>& G) {
  string person1Building, person2Building;

  set<long long> buildingNodes;
  for (const auto& building : buildings) {
    buildingNodes.insert(building.id);
  }

  cout << endl;
  cout << "Enter person 1's building (partial name or abbreviation), or #> ";
  getline(cin, person1Building);

  while (person1Building != "#") {
    cout << "Enter person 2's building (partial name or abbreviation)> ";
    getline(cin, person2Building);

    // Look up buildings by query
    BuildingInfo p1 = getBuildingInfo(buildings, person1Building);
    BuildingInfo p2 = getBuildingInfo(buildings, person2Building);
    Coordinates P1Coords, P2Coords;
    string P1Name, P2Name;

    if (p1.id == -1) {
      cout << "Person 1's building not found" << endl;
    } else if (p2.id == -1) {
      cout << "Person 2's building not found" << endl;
    } else {
      cout << endl;
      cout << "Person 1's point:" << endl;
      cout << " " << p1.name << endl;
      cout << " " << p1.id << endl;
      cout << " (" << p1.location.lat << ", " << p1.location.lon << ")" << endl;
      cout << "Person 2's point:" << endl;
      cout << " " << p2.name << endl;
      cout << " " << p2.id << endl;
      cout << " (" << p2.location.lon << ", " << p2.location.lon << ")" << endl;

      Coordinates centerCoords = centerBetween2Points(p1.location, p2.location);
      BuildingInfo dest = getClosestBuilding(buildings, centerCoords);

      cout << "Destination Building:" << endl;
      cout << " " << dest.name << endl;
      cout << " " << dest.id << endl;
      cout << " (" << dest.location.lat << ", " << dest.location.lon << ")"
           << endl;

      vector<long long> P1Path = dijkstra(G, p1.id, dest.id, buildingNodes);
      vector<long long> P2Path = dijkstra(G, p2.id, dest.id, buildingNodes);

      // This should NEVER happen with how the graph is built
      if (P1Path.empty() || P2Path.empty()) {
        cout << endl;
        cout << "At least one person was unable to reach the destination "
                "building. Is an edge missing?"
             << endl;
        cout << endl;
      } else {
        cout << endl;
        cout << "Person 1's distance to dest: " << pathLength(G, P1Path);
        cout << " miles" << endl;
        cout << "Path: ";
        outputPath(P1Path);
        cout << endl;
        cout << "Person 2's distance to dest: " << pathLength(G, P2Path);
        cout << " miles" << endl;
        cout << "Path: ";
        outputPath(P2Path);
      }
    }

    //
    // another navigation?
    //
    cout << endl;
    cout << "Enter person 1's building (partial name or abbreviation), or #> ";
    getline(cin, person1Building);
  }
}
