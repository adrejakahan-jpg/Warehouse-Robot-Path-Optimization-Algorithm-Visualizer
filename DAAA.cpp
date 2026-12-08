#include <iostream>
#include <vector>
#include <queue>
#include <cmath>
#include <algorithm>
#include <iomanip>
#include <climits>

using namespace std;

struct Point {
    int r, c;
    bool operator==(const Point& other) const {
        return r == other.r && c == other.c;
    }
    bool operator!=(const Point& other) const {
        return !(*this == other);
    }
};

struct SearchResult {
    string algoName;
    bool found = false;
    int pathCost = 0;
    int exploredCount = 0;
    vector<vector<char>> visualGrid;
};

// 4-directional movement (Up, Down, Left, Right)
const int dr[4] = {-1, 1, 0, 0};
const int dc[4] = {0, 0, -1, 1};

class WarehouseVisualizer {
private:
    int rows, cols;
    vector<vector<char>> baseGrid;
    Point startPos, goalPos;

    bool isValid(int r, int c) const {
        return r >= 0 && r < rows && c >= 0 && c < cols && baseGrid[r][c] != '#';
    }

    int manhattan(Point a, Point b) const {
        return abs(a.r - b.r) + abs(a.c - b.c);
    }

    void reconstructPath(SearchResult& res, const vector<vector<Point>>& parent) const {
        Point curr = goalPos;
        int steps = 0;
        while (curr != startPos) {
            if (curr != goalPos) {
                res.visualGrid[curr.r][curr.c] = '*';
            }
            curr = parent[curr.r][curr.c];
            steps++;
        }
        res.pathCost = steps;
    }

public:
    WarehouseVisualizer(int r = 10, int c = 15) : rows(r), cols(c) {
        loadDefaultWarehouse();
    }

    void loadDefaultWarehouse() {
        rows = 10;
        cols = 15;
        baseGrid.assign(rows, vector<char>(cols, '.'));
        startPos = {1, 1};
        goalPos = {8, 13};

        // Add shelf obstacles (#)
        for (int r = 1; r <= 6; r++) baseGrid[r][4] = '#';
        for (int r = 3; r <= 8; r++) baseGrid[r][8] = '#';
        for (int r = 1; r <= 5; r++) baseGrid[r][11] = '#';

        baseGrid[startPos.r][startPos.c] = 'S';
        baseGrid[goalPos.r][goalPos.c] = 'G';
    }

    void setupCustomWarehouse() {
        cout << "Enter grid rows and columns (e.g., 10 15): ";
        cin >> rows >> cols;
        if (rows < 3 || cols < 3) {
            cout << "Grid too small. Resetting to 10x15.\n";
            loadDefaultWarehouse();
            return;
        }

        baseGrid.assign(rows, vector<char>(cols, '.'));

        cout << "Enter Start coordinates (row col, 0-indexed): ";
        cin >> startPos.r >> startPos.c;
        cout << "Enter Goal coordinates (row col, 0-indexed): ";
        cin >> goalPos.r >> goalPos.c;

        if (startPos.r < 0 || startPos.r >= rows || startPos.c < 0 || startPos.c >= cols ||
            goalPos.r < 0 || goalPos.r >= rows || goalPos.c < 0 || goalPos.c >= cols ||
            startPos == goalPos) {
            cout << "Invalid coordinates! Loading default warehouse.\n";
            loadDefaultWarehouse();
            return;
        }

        int obstacles;
        cout << "Enter number of shelf obstacles: ";
        cin >> obstacles;
        for (int i = 0; i < obstacles; i++) {
            int r, c;
            cout << "Shelf " << i + 1 << " (row col): ";
            cin >> r >> c;
            if (r >= 0 && r < rows && c >= 0 && c < cols &&
                Point{r, c} != startPos && Point{r, c} != goalPos) {
                baseGrid[r][c] = '#';
            }
        }

        baseGrid[startPos.r][startPos.c] = 'S';
        baseGrid[goalPos.r][goalPos.c] = 'G';
    }

    void printGrid(const vector<vector<char>>& grid) const {
        cout << "\nLegend: [S] Start  [G] Goal  [#] Shelf  [*] Path  [+] Explored  [.] Aisle\n\n";
        for (int r = 0; r < rows; r++) {
            for (int c = 0; c < cols; c++) {
                cout << grid[r][c] << ' ';
            }
            cout << '\n';
        }
    }

    // 1. Breadth-First Search (BFS)
    SearchResult runBFS() const {
        SearchResult res;
        res.algoName = "BFS";
        res.visualGrid = baseGrid;

        vector<vector<bool>> visited(rows, vector<bool>(cols, false));
        vector<vector<Point>> parent(rows, vector<Point>(cols, {-1, -1}));
        queue<Point> q;

        q.push(startPos);
        visited[startPos.r][startPos.c] = true;

        while (!q.empty()) {
            Point curr = q.front();
            q.pop();
            res.exploredCount++;

            if (curr != startPos && curr != goalPos) {
                res.visualGrid[curr.r][curr.c] = '+';
            }

            if (curr == goalPos) {
                res.found = true;
                reconstructPath(res, parent);
                return res;
            }

            for (int i = 0; i < 4; i++) {
                int nr = curr.r + dr[i];
                int nc = curr.c + dc[i];
                if (isValid(nr, nc) && !visited[nr][nc]) {
                    visited[nr][nc] = true;
                    parent[nr][nc] = curr;
                    q.push({nr, nc});
                }
            }
        }
        return res;
    }

    // 2. Dijkstra's Algorithm
    SearchResult runDijkstra() const {
        SearchResult res;
        res.algoName = "Dijkstra";
        res.visualGrid = baseGrid;

        vector<vector<int>> dist(rows, vector<int>(cols, INT_MAX));
        vector<vector<bool>> visited(rows, vector<bool>(cols, false));
        vector<vector<Point>> parent(rows, vector<Point>(cols, {-1, -1}));

        using Node = pair<int, pair<int, int>>; // {cost, {r, c}}
        priority_queue<Node, vector<Node>, greater<Node>> pq;

        dist[startPos.r][startPos.c] = 0;
        pq.push({0, {startPos.r, startPos.c}});

        while (!pq.empty()) {
            auto [cost, pos] = pq.top();
            pq.pop();
            Point curr{pos.first, pos.second};

            if (visited[curr.r][curr.c]) continue;
            visited[curr.r][curr.c] = true;
            res.exploredCount++;

            if (curr != startPos && curr != goalPos) {
                res.visualGrid[curr.r][curr.c] = '+';
            }

            if (curr == goalPos) {
                res.found = true;
                reconstructPath(res, parent);
                return res;
            }

            for (int i = 0; i < 4; i++) {
                int nr = curr.r + dr[i];
                int nc = curr.c + dc[i];
                if (isValid(nr, nc) && !visited[nr][nc]) {
                    int newCost = cost + 1; // Equal step cost = 1
                    if (newCost < dist[nr][nc]) {
                        dist[nr][nc] = newCost;
                        parent[nr][nc] = curr;
                        pq.push({newCost, {nr, nc}});
                    }
                }
            }
        }
        return res;
    }

    // 3. A* Search (Manhattan Distance Heuristic)
    SearchResult runAStar() const {
        SearchResult res;
        res.algoName = "A* Search";
        res.visualGrid = baseGrid;

        vector<vector<int>> gScore(rows, vector<int>(cols, INT_MAX));
        vector<vector<bool>> closed(rows, vector<bool>(cols, false));
        vector<vector<Point>> parent(rows, vector<Point>(cols, {-1, -1}));

        using Node = pair<int, pair<int, int>>; // {fScore, {r, c}}
        priority_queue<Node, vector<Node>, greater<Node>> openSet;

        gScore[startPos.r][startPos.c] = 0;
        openSet.push({manhattan(startPos, goalPos), {startPos.r, startPos.c}});

        while (!openSet.empty()) {
            auto [f, pos] = openSet.top();
            openSet.pop();
            Point curr{pos.first, pos.second};

            if (closed[curr.r][curr.c]) continue;
            closed[curr.r][curr.c] = true;
            res.exploredCount++;

            if (curr != startPos && curr != goalPos) {
                res.visualGrid[curr.r][curr.c] = '+';
            }

            if (curr == goalPos) {
                res.found = true;
                reconstructPath(res, parent);
                return res;
            }

            for (int i = 0; i < 4; i++) {
                int nr = curr.r + dr[i];
                int nc = curr.c + dc[i];
                if (isValid(nr, nc) && !closed[nr][nc]) {
                    int tentativeG = gScore[curr.r][curr.c] + 1;
                    if (tentativeG < gScore[nr][nc]) {
                        gScore[nr][nc] = tentativeG;
                        parent[nr][nc] = curr;
                        int fScore = tentativeG + manhattan({nr, nc}, goalPos);
                        openSet.push({fScore, {nr, nc}});
                    }
                }
            }
        }
        return res;
    }

    void displaySingleResult(const SearchResult& res) const {
        cout << "\n============================================\n";
        cout << " Algorithm: " << res.algoName << "\n";
        cout << "============================================\n";
        if (!res.found) {
            printGrid(res.visualGrid);
            cout << "\nResult: No path exists! Goal is unreachable.\n";
        } else {
            printGrid(res.visualGrid);
            cout << "\nRoute Cost (Steps): " << res.pathCost << "\n";
            cout << "Explored Cells:     " << res.exploredCount << "\n";
        }
    }

    void compareAll() const {
        SearchResult bfsRes = runBFS();
        SearchResult dijRes = runDijkstra();
        SearchResult astarRes = runAStar();

        cout << "\n==========================================================\n";
        cout << "               ALGORITHM COMPARISON SUMMARY               \n";
        cout << "==========================================================\n";
        cout << left << setw(15) << "Algorithm"
             << setw(15) << "Status"
             << setw(15) << "Route Cost"
             << setw(15) << "Explored Cells" << "\n";
        cout << "----------------------------------------------------------\n";

        for (const auto& r : {bfsRes, dijRes, astarRes}) {
            cout << left << setw(15) << r.algoName
                 << setw(15) << (r.found ? "Path Found" : "No Path")
                 << setw(15) << (r.found ? to_string(r.pathCost) : "N/A")
                 << setw(15) << r.exploredCount << "\n";
        }
        cout << "==========================================================\n";
    }
};

int main() {
    WarehouseVisualizer warehouse;
    int choice;

    while (true) {
        cout << "\n============================================\n";
        cout << "  WAREHOUSE ROBOT PATH OPTIMIZATION (DAA)   \n";
        cout << "============================================\n";
        cout << "1. Run BFS\n";
        cout << "2. Run Dijkstra\n";
        cout << "3. Run A* Search\n";
        cout << "4. Compare All Algorithms\n";
        cout << "5. Reset to Default Warehouse\n";
        cout << "6. Configure Custom Warehouse Grid\n";
        cout << "0. Exit\n";
        cout << "Enter choice: ";
        cin >> choice;

        if (cin.fail()) {
            cin.clear();
            cin.ignore(10000, '\n');
            continue;
        }

        switch (choice) {
            case 1: warehouse.displaySingleResult(warehouse.runBFS()); break;
            case 2: warehouse.displaySingleResult(warehouse.runDijkstra()); break;
            case 3: warehouse.displaySingleResult(warehouse.runAStar()); break;
            case 4: warehouse.compareAll(); break;
            case 5:
                warehouse.loadDefaultWarehouse();
                cout << "Warehouse reset to default obstacle corridor.\n";
                break;
            case 6:
                warehouse.setupCustomWarehouse();
                break;
            case 0:
                cout << "Exiting simulator.\n";
                return 0;
            default:
                cout << "Invalid choice. Try again.\n";
        }
    }
}