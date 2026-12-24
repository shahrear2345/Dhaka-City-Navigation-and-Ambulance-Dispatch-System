#include <iostream>
#include <vector>
#include <queue>
#include <string>
#include <algorithm>
#include <iomanip>
#include <ctime>

using namespace std;

const double INF    = 1e18;
const int    INFINT = 2147483647;

const double AMBULANCE_SPEED_KMH = 40.0;

const int MIRPUR      = 0;
const int UTTARA      = 1;
const int GULSHAN     = 2;
const int BANANI      = 3;
const int MOHAKHALI   = 4;
const int FARMGATE    = 5;
const int DHANMONDI   = 6;
const int SHAHBAG     = 7;
const int MOTIJHEEL   = 8;
const int OLD_DHAKA   = 9;
const int JATRABARI   = 10;
const int RAMPURA     = 11;
const int EWU         = 12;   
const int BADDA       = 13;
const int KHILGAON    = 14;
const int TEJGAON     = 15;
const int MALIBAGH    = 16;
const int DEMRA       = 17;
const int NARAYANGANJ = 18;
const int NUM_AREAS   = 19;

struct Edge {
    int    to;
    double dist;
};

struct Hospital {
    string name;
    string specialty;
    string phone;       
    int    areaNode;
    double walkKm;
};

struct DijkstraResult {
    vector<double> dist;
    vector<int>    parent;
};

struct BFSResult {
    vector<int> stops;
    vector<int> parent;
};

struct HospitalResult {
    int         hospitalIdx;
    double      roadDist;
    double      totalDist;
    vector<int> path;
};

class Graph {
public:
    int                  N;
    vector<string>       areaName;
    vector<vector<Edge>> adj;

    Graph(int n) : N(n), areaName(n), adj(n) {}

    void setName(int id, const string& name) { areaName[id] = name; }

    void addRoad(int u, int v, double km) {
        Edge e1; e1.to = v; e1.dist = km;
        Edge e2; e2.to = u; e2.dist = km;
        adj[u].push_back(e1);
        adj[v].push_back(e2);
    }

    DijkstraResult dijkstra(int src) const {
        DijkstraResult result;
        result.dist.assign(N, INF);
        result.parent.assign(N, -1);

        priority_queue<pair<double,int>,
                       vector<pair<double,int>>,
                       greater<pair<double,int> > > pq;

        result.dist[src] = 0.0;
        pq.push(make_pair(0.0, src));

        while (!pq.empty()) {
            double d = pq.top().first;
            int    u = pq.top().second;
            pq.pop();

            if (d > result.dist[u]) continue;

            for (int i = 0; i < (int)adj[u].size(); i++) {
                int    v    = adj[u][i].to;
                double w    = adj[u][i].dist;
                double newD = result.dist[u] + w;
                if (newD < result.dist[v]) {
                    result.dist[v]   = newD;
                    result.parent[v] = u;
                    pq.push(make_pair(newD, v));
                }
            }
        }
        return result;
    }

    BFSResult bfs(int src) const {
        BFSResult result;
        result.stops.assign(N, INFINT);
        result.parent.assign(N, -1);
        queue<int> q;
        result.stops[src] = 0;
        q.push(src);
        while (!q.empty()) {
            int u = q.front(); q.pop();
            for (int i = 0; i < (int)adj[u].size(); i++) {
                int v = adj[u][i].to;
                if (result.stops[v] == INFINT) {
                    result.stops[v]  = result.stops[u] + 1;
                    result.parent[v] = u;
                    q.push(v);
                }
            }
        }
        return result;
    }

    vector<int> getPath(const vector<int>& parent, int src, int dst) const {
        vector<int> path;
        for (int cur = dst; cur != -1; cur = parent[cur])
            path.push_back(cur);
        if (path.empty() || path.back() != src)
            return vector<int>();
        reverse(path.begin(), path.end());
        return path;
    }

    double pathDist(const vector<int>& path) const {
        double total = 0.0;
        for (int i = 0; i + 1 < (int)path.size(); i++) {
            for (int j = 0; j < (int)adj[path[i]].size(); j++) {
                if (adj[path[i]][j].to == path[i+1]) {
                    total += adj[path[i]][j].dist;
                    break;
                }
            }
        }
        return total;
    }
};

void buildMap(Graph& G, vector<Hospital>& hospitals) {

    G.setName(MIRPUR,      "Mirpur");
    G.setName(UTTARA,      "Uttara");
    G.setName(GULSHAN,     "Gulshan");
    G.setName(BANANI,      "Banani");
    G.setName(MOHAKHALI,   "Mohakhali");
    G.setName(FARMGATE,    "Farmgate");
    G.setName(DHANMONDI,   "Dhanmondi");
    G.setName(SHAHBAG,     "Shahbag");
    G.setName(MOTIJHEEL,   "Motijheel");
    G.setName(OLD_DHAKA,   "Old Dhaka");
    G.setName(JATRABARI,   "Jatrabari");
    G.setName(RAMPURA,     "Rampura");
    G.setName(EWU,         "EWU");
    G.setName(BADDA,       "Badda");
    G.setName(KHILGAON,    "Khilgaon");
    G.setName(TEJGAON,     "Tejgaon");
    G.setName(MALIBAGH,    "Malibagh");
    G.setName(DEMRA,       "Demra");
    G.setName(NARAYANGANJ, "Narayanganj");

    G.addRoad(UTTARA,      MIRPUR,       8.0);
    G.addRoad(UTTARA,      GULSHAN,      9.0);
    G.addRoad(MIRPUR,      MOHAKHALI,    7.0);
    G.addRoad(MIRPUR,      FARMGATE,     8.5);
    G.addRoad(GULSHAN,     BANANI,       2.5);
    G.addRoad(GULSHAN,     MOHAKHALI,    3.0);
    G.addRoad(GULSHAN,     EWU,          4.0);
    G.addRoad(BANANI,      MOHAKHALI,    1.8);
    G.addRoad(BANANI,      TEJGAON,      3.0);
    G.addRoad(MOHAKHALI,   FARMGATE,     3.5);
    G.addRoad(MOHAKHALI,   TEJGAON,      2.5);
    G.addRoad(FARMGATE,    DHANMONDI,    3.0);
    G.addRoad(FARMGATE,    SHAHBAG,      2.5);
    G.addRoad(FARMGATE,    TEJGAON,      2.0);
    G.addRoad(DHANMONDI,   SHAHBAG,      2.5);
    G.addRoad(SHAHBAG,     MOTIJHEEL,    4.0);
    G.addRoad(SHAHBAG,     MALIBAGH,     3.5);
    G.addRoad(EWU,         RAMPURA,      1.0);
    G.addRoad(RAMPURA,     MOTIJHEEL,    4.0);
    G.addRoad(RAMPURA,     KHILGAON,     2.5);
    G.addRoad(RAMPURA,     MALIBAGH,     3.0);
    G.addRoad(BADDA,       EWU,          2.0);
    G.addRoad(BADDA,       GULSHAN,      3.5);
    G.addRoad(KHILGAON,    MOTIJHEEL,    3.0);
    G.addRoad(KHILGAON,    MALIBAGH,     2.0);
    G.addRoad(KHILGAON,    JATRABARI,    5.0);
    G.addRoad(MALIBAGH,    MOTIJHEEL,    3.5);
    G.addRoad(TEJGAON,     MALIBAGH,     3.0);
    G.addRoad(MOTIJHEEL,   OLD_DHAKA,    3.5);
    G.addRoad(OLD_DHAKA,   JATRABARI,    4.5);
    G.addRoad(JATRABARI,   DEMRA,        6.0);
    G.addRoad(DEMRA,       NARAYANGANJ,  5.0);
    G.addRoad(JATRABARI,   NARAYANGANJ,  8.0);

    hospitals.clear();
    Hospital h;

    h.name="National Heart Foundation Hospital"; h.specialty="Cardiology";        h.phone="02-9005978";  h.areaNode=MIRPUR;    h.walkKm=0.5; hospitals.push_back(h);
    h.name="Kuwait-Bangladesh Govt. Hospital";   h.specialty="General";            h.phone="02-8012345";  h.areaNode=MIRPUR;    h.walkKm=0.8; hospitals.push_back(h);
    h.name="Greenland Hospital";                 h.specialty="Multi-specialty";    h.phone="02-8923456";  h.areaNode=UTTARA;    h.walkKm=0.6; hospitals.push_back(h);
    h.name="Gonoshastho Nagar Hospital";         h.specialty="General";            h.phone="02-8934567";  h.areaNode=UTTARA;    h.walkKm=0.7; hospitals.push_back(h);
    h.name="United Hospital";                    h.specialty="Multi-specialty";    h.phone="10666";        h.areaNode=GULSHAN;   h.walkKm=0.5; hospitals.push_back(h);
    h.name="Kidney Foundation Hospital";         h.specialty="Nephrology";         h.phone="02-9888401";  h.areaNode=GULSHAN;   h.walkKm=0.9; hospitals.push_back(h);
    h.name="Bumrungrad International Clinic";    h.specialty="Multi-specialty";    h.phone="02-9888123";  h.areaNode=BANANI;    h.walkKm=0.6; hospitals.push_back(h);
    h.name="ICDDR,B Hospital";                   h.specialty="Infectious Disease"; h.phone="02-9827001";  h.areaNode=MOHAKHALI; h.walkKm=0.4; hospitals.push_back(h);
    h.name="Samorita Hospital";                  h.specialty="General";            h.phone="02-9119009";  h.areaNode=FARMGATE;  h.walkKm=0.5; hospitals.push_back(h);
    h.name="Labaid Specialized Hospital";        h.specialty="Cardiac/General";    h.phone="02-9676219";  h.areaNode=DHANMONDI; h.walkKm=0.6; hospitals.push_back(h);
    h.name="Central Hospital";                   h.specialty="General";            h.phone="02-9612345";  h.areaNode=DHANMONDI; h.walkKm=0.7; hospitals.push_back(h);
    h.name="Ibn Sina Hospital Dhanmondi";        h.specialty="Multi-specialty";    h.phone="02-9671234";  h.areaNode=DHANMONDI; h.walkKm=0.8; hospitals.push_back(h);
    h.name="BSMMU / PG Hospital";               h.specialty="All - Govt.";         h.phone="02-9661234";  h.areaNode=SHAHBAG;   h.walkKm=0.3; hospitals.push_back(h);
    h.name="BIRDEM General Hospital";            h.specialty="Diabetes/Endocrine"; h.phone="02-8616641";  h.areaNode=SHAHBAG;   h.walkKm=0.5; hospitals.push_back(h);
    h.name="Islami Bank Hospital";               h.specialty="General";            h.phone="02-9567890";  h.areaNode=MOTIJHEEL; h.walkKm=0.5; hospitals.push_back(h);
    h.name="Mitford Hospital (SSMC)";            h.specialty="General - Govt.";    h.phone="02-7112345";  h.areaNode=OLD_DHAKA; h.walkKm=0.6; hospitals.push_back(h);
    h.name="Fuad Al-Khatib Hospital";            h.specialty="General";            h.phone="02-7543210";  h.areaNode=JATRABARI; h.walkKm=0.7; hospitals.push_back(h);
    h.name="Pentastar Hospital";                 h.specialty="General";            h.phone="02-9345678";  h.areaNode=RAMPURA;   h.walkKm=0.4; hospitals.push_back(h);
    h.name="Labaid Diagnostic Badda";            h.specialty="Diagnostic";         h.phone="02-9887654";  h.areaNode=EWU;       h.walkKm=0.3; hospitals.push_back(h);
}

void printLine(char c, int n) {
    for (int i = 0; i < n; i++) cout << c;
    cout << endl;
}
void printLine() { printLine('-', 65); }

void printHeader() {
    printLine('=', 65);
    cout << "   DHAKA CITY NAVIGATION SYSTEM " << endl;
    printLine('=', 65);
}

void printRoute(const Graph& G, const vector<int>& path) {
    if (path.empty()) { cout << "   Route: [No path found]" << endl; return; }
    cout << "   Route: ";
    for (int i = 0; i < (int)path.size(); i++) {
        cout << G.areaName[path[i]];
        if (i + 1 < (int)path.size()) cout << " -> ";
    }
    cout << endl;
}

void printAreaMenu(const Graph& G) {
    printLine();
    cout << "  Locations on the map:" << endl;
    printLine();
    for (int i = 0; i < G.N; i++)
        cout << "  [" << setw(2) << i << "]  " << G.areaName[i] << endl;
    printLine();
}

void printHospitalMenu(const vector<Hospital>& H, const Graph& G) {
    printLine();
    cout << "   Hospitals on the map:" << endl;
    printLine();
    for (int i = 0; i < (int)H.size(); i++)
        cout << "   [" << setw(2) << i << "]  "
             << H[i].name << "  (" << G.areaName[H[i].areaNode] << ")" << endl;
    printLine();
}

string formatTime(double minutes) {
    int mins = (int)minutes;
    int secs = (int)((minutes - mins) * 60);
    string result = "";
    if (mins > 0) {
        result += to_string(mins) + " min ";
    }
    result += to_string(secs) + " sec";
    return result;
}

bool cmpHospital(const HospitalResult& a, const HospitalResult& b) {
    return a.totalDist < b.totalDist;
}

vector<HospitalResult> findNearestHospitals(const Graph& G,
                                             const vector<Hospital>& hospitals,
                                             int src) {
    DijkstraResult res = G.dijkstra(src);
    vector<HospitalResult> results;

    for (int i = 0; i < (int)hospitals.size(); i++) {
        int    node = hospitals[i].areaNode;
        double road = res.dist[node];
        if (road >= INF) continue;

        HospitalResult hr;
        hr.hospitalIdx = i;
        hr.roadDist    = road;
        hr.totalDist   = road + hospitals[i].walkKm;
        hr.path        = G.getPath(res.parent, src, node);
        results.push_back(hr);
    }

    sort(results.begin(), results.end(), cmpHospital);
    return results;
}

void modePlaceToPlace(const Graph& G) {
    printAreaMenu(G);
    int src, dst;
    cout << "   Source location ID      : "; cin >> src;
    cout << "   Destination location ID : "; cin >> dst;

    if (src < 0 || src >= G.N || dst < 0 || dst >= G.N) {
        cout << "   Invalid ID! Try again." << endl; return;
    }

    DijkstraResult res = G.dijkstra(src);
    vector<int> path   = G.getPath(res.parent, src, dst);

    cout << endl; printLine();
    cout << "   FROM : " << G.areaName[src] << endl;
    cout << "   TO   : " << G.areaName[dst]  << endl;
    printLine();

    if (path.empty() || res.dist[dst] >= INF) {
        cout << "   No path found." << endl; printLine(); return;
    }

    printRoute(G, path);
    cout << fixed << setprecision(1);
    cout << "   Total Distance : " << res.dist[dst]        << " km" << endl;
    cout << "   Total Stops    : " << (int)path.size() - 1 << endl;
    printLine();
}

void modeNearestHospital(const Graph& G, const vector<Hospital>& hospitals) {
    printAreaMenu(G);
    int src;
    cout << "   Your current location ID : "; cin >> src;

    if (src < 0 || src >= G.N) {
        cout << "   Invalid ID! Try again." << endl; return;
    }

    vector<HospitalResult> results = findNearestHospitals(G, hospitals, src);

    cout << endl; printLine();
    cout << "   FROM: " << G.areaName[src] << endl;
    printLine();

    if (results.empty()) {
        cout << "   No hospitals reachable." << endl; printLine(); return;
    }

    cout << "   TOP 4 NEAREST HOSPITALS  (road + walk to gate):" << endl << endl;

    int show = (int)results.size() < 4 ? (int)results.size() : 4;
    for (int r = 0; r < show; r++) {
        const HospitalResult& hr = results[r];
        const Hospital&       h  = hospitals[hr.hospitalIdx];
        cout << fixed << setprecision(1);
        cout << "   #" << r+1 << "  " << h.name                  << endl;
        cout << "       Area      : " << G.areaName[h.areaNode]   << endl;
        cout << "       Specialty : " << h.specialty              << endl;
        printRoute(G, hr.path);
        cout << "       Road dist : " << hr.roadDist  << " km"    << endl;
        cout << "       Walk dist : " << h.walkKm     << " km"    << endl;
        cout << "       TOTAL     : " << hr.totalDist << " km"    << endl << endl;
    }

    printLine();
    cout << "   NEAREST  : " << hospitals[results[0].hospitalIdx].name << endl;
    cout << "   DISTANCE : " << results[0].totalDist << " km total"    << endl;
    printLine();
}

void modePlaceToHospital(const Graph& G, const vector<Hospital>& hospitals) {
    printAreaMenu(G);
    int src;
    cout << "   Your current location ID : "; cin >> src;

    if (src < 0 || src >= G.N) {
        cout << "   Invalid ID! Try again." << endl; return;
    }

    printHospitalMenu(hospitals, G);
    int hi;
    cout << "   Target hospital ID : "; cin >> hi;

    if (hi < 0 || hi >= (int)hospitals.size()) {
        cout << "   Invalid hospital ID! Try again." << endl; return;
    }

    int dst = hospitals[hi].areaNode;
    DijkstraResult res = G.dijkstra(src);
    vector<int> path   = G.getPath(res.parent, src, dst);

    cout << endl; printLine();
    cout << "   FROM : " << G.areaName[src]                       << endl;
    cout << "   TO   : " << hospitals[hi].name
         << " (" << G.areaName[dst] << ")"                        << endl;
    cout << "   TYPE : " << hospitals[hi].specialty                << endl;
    printLine();

    if (path.empty() || res.dist[dst] >= INF) {
        cout << "   No path found." << endl; printLine(); return;
    }

    printRoute(G, path);
    cout << fixed << setprecision(1);
    double road   = res.dist[dst];
    double walkIn = hospitals[hi].walkKm;
    cout << "   Road distance         : " << road          << " km" << endl;
    cout << "   Walk to hospital gate : " << walkIn        << " km" << endl;
    cout << "   TOTAL DISTANCE        : " << road + walkIn << " km" << endl;
    printLine();
}

void modeBFS(const Graph& G) {
    printAreaMenu(G);
    int src, dst;
    cout << "   Source location ID      : "; cin >> src;
    cout << "   Destination location ID : "; cin >> dst;

    if (src < 0 || src >= G.N || dst < 0 || dst >= G.N) {
        cout << "   Invalid ID! Try again." << endl; return;
    }

    BFSResult   res  = G.bfs(src);
    vector<int> path = G.getPath(res.parent, src, dst);

    cout << endl; printLine();
    cout << "   BFS - Fewest Stops Route:"           << endl;
    cout << "   FROM : " << G.areaName[src]           << endl;
    cout << "   TO   : " << G.areaName[dst]           << endl;
    printLine();

    if (path.empty() || res.stops[dst] == INFINT) {
        cout << "   No path found." << endl; printLine(); return;
    }

    printRoute(G, path);
    cout << "   Total Stops   : " << res.stops[dst]   << endl;
    cout << fixed << setprecision(1);
    cout << "   Road Distance : " << G.pathDist(path) << " km" << endl;
    printLine();
    printLine();
}

void modeAmbulanceEmergency(const Graph& G, const vector<Hospital>& hospitals) {

    cout << endl;
    cout << "   AMBULANCE FOR EMERGENCY   " << endl;
    cout << "   NATIONAL EMERGENCY: 999        " << endl;
    cout << endl;

    printAreaMenu(G);
    int src;
    cout << "   Enter your current location ID : ";
    cin >> src;

    if (src < 0 || src >= G.N) {
        cout << "  Invalid location! Call 999 manually!" << endl; return;
    }

    cin.ignore();
    string patientName, condition;
    cout << "   Patient name      : "; getline(cin, patientName);
    cout << "   Condition / injury: "; getline(cin, condition);

    vector<HospitalResult> results = findNearestHospitals(G, hospitals, src);

    if (results.empty()) {
        cout << endl;
        cout << "  NO HOSPITALS REACHABLE! CALL 999 IMMEDIATELY!" << endl;
        return;
    }

    time_t now = time(0);
    char   timeStr[64];
    strftime(timeStr, sizeof(timeStr), "%Y-%m-%d %H:%M:%S", localtime(&now));

    const HospitalResult& primary = results[0];
    const Hospital&       h1      = hospitals[primary.hospitalIdx];

    double totalKm      = primary.totalDist;
    double etaMinutes   = (totalKm / AMBULANCE_SPEED_KMH) * 60.0;

    cout << endl;
    cout << " AMBULANCE DISPATCHED " << endl;
    cout << "   Dispatch Time   : " << timeStr                     << endl;
    cout << "   Patient Name    : " << patientName                 << endl;
    cout << "   Condition       : " << condition                   << endl;
    cout << "   Pickup Location : " << G.areaName[src]             << endl;
    printLine();

    cout << "   PRIMARY HOSPITAL (NEAREST):" << endl;
    cout << "   Hospital  : " << h1.name                           << endl;
    cout << "   Specialty : " << h1.specialty                      << endl;
    cout << "   Phone     : " << h1.phone                          << endl;
    printRoute(G, primary.path);
    cout << fixed << setprecision(1);
    cout << "   Road dist : " << primary.roadDist  << " km"        << endl;
    cout << "   Walk dist : " << h1.walkKm         << " km"        << endl;
    cout << "   TOTAL     : " << totalKm           << " km"        << endl;
    cout << "   ETA       : " << formatTime(etaMinutes)
         << "  (at " << (int)AMBULANCE_SPEED_KMH << " km/h avg)"  << endl;
    printLine();

    int backups = (int)results.size() - 1;
    if (backups > 3) backups = 3;

    if (backups > 0) {
        cout << "   BACKUP HOSPITALS:" << endl << endl;
        for (int b = 0; b < backups; b++) {
            const HospitalResult& hr = results[b + 1];
            const Hospital&       hb = hospitals[hr.hospitalIdx];
            double bEta = (hr.totalDist / AMBULANCE_SPEED_KMH) * 60.0;

            cout << "   #" << b+2 << "  " << hb.name              << endl;
            cout << "       Specialty : " << hb.specialty          << endl;
            cout << "       Phone     : " << hb.phone              << endl;
            printRoute(G, hr.path);
            cout << "       Total     : " << fixed << setprecision(1)
                 << hr.totalDist << " km"                          << endl;
            cout << "       ETA       : " << formatTime(bEta)      << endl;
            cout << endl;
        }
    }

    cout << "   EMERGENCY NUMBERS:" << endl;
    cout << "   National Emergency  : 999"                         << endl;
    cout << "   Ambulance (DGHS)    : 16767"                       << endl;
    cout << "   Fire Service        : 9555555"                     << endl;
    cout << "   Police              : 100"                         << endl;
    cout << " STAY CALM - HELP IS ON THE WAY "            << endl;
    cout << endl;
}

int main() {
    Graph            G(NUM_AREAS);
    vector<Hospital> hospitals;
    buildMap(G, hospitals);

    int choice;
    do {
        cout << endl;
        cout << "   Navigation System"                                    << endl;
        printLine('-', 45);
        cout << "   [1]  Place to Place "   << endl;
        cout << "   [2]  Nearest Hospital from my Location"         << endl;
        cout << "   [3]  Place to Hospital"                         << endl;
        cout << "   [4]  Fewest Stops"                 << endl;
        cout << "   [5]  AMBULANCE EMERGENCY "               << endl;
        cout << "   [0]  Exit"                                      << endl;
        printLine('-', 45);
        cout << "   Choose: ";
        cin  >> choice;
        cout << endl;

        switch (choice) {
            case 1: modePlaceToPlace(G);                    break;
            case 2: modeNearestHospital(G, hospitals);      break;
            case 3: modePlaceToHospital(G, hospitals);      break;
            case 4: modeBFS(G);                             break;
            case 5: modeAmbulanceEmergency(G, hospitals);   break;
            case 0: break;
            default:
                cout << " Invalid choice. Enter 0-5." << endl;
        }
    } while (choice != 0);

    cout << endl << "   Goodbye! Stay safe. " << endl << endl;
    return 0;
}


