%% UAV Path Planning & Trajectory Tracking with Obstacle Avoidance
% Enhanced simulation with video recording, realistic environment

clear; close all; clc;

%% Video Recording Setup
videoFile = 'UAV_Simulation.mp4';
v = VideoWriter(videoFile, 'Motion JPEG AVI');
videoFile = 'UAV_Simulation.avi';
v.FrameRate = 60;
v.Quality = 95;
open(v);

%% Environment Setup
% Define workspace boundaries
xLim = [0 500];
yLim = [0 500];
zLim = [0 200];

% Generate realistic buildings (reduced to 8)
numBuildings = 8;
buildings = generateRealisticBuildings(numBuildings, xLim, yLim, zLim);

% Generate road network
roads = generateRoadNetwork(xLim, yLim);

% Generate vehicles on roads
numVehicles = 15;
vehicles = generateVehicles(numVehicles, roads, xLim, yLim);

% Generate trees
numTrees = 40;
trees = generateTrees(numTrees, xLim, yLim, buildings, roads);

% Define start and goal positions
startPos = [50, 50, 100];
goalPos = [450, 450, 120];

%% Path Planning using RRT*
disp('Running RRT* path planning...');
maxIterations = 3000;
stepSize = 20;
goalRadius = 30;
searchRadius = 50;

% Run RRT* algorithm
[path, tree] = rrtStar(startPos, goalPos, buildings, maxIterations, ...
                       stepSize, goalRadius, searchRadius, xLim, yLim, zLim);

if isempty(path)
    error('No path found! Try adjusting parameters.');
end

disp(['Path found with ', num2str(size(path, 1)), ' waypoints']);

%% Smooth the path
smoothPath = smoothTrajectory(path, 10);

%% UAV Parameters
uav.pos = startPos;
uav.vel = [0, 0, 0];
uav.maxSpeed = 15; % m/s
uav.maxAccel = 3; % m/s^2
uav.lookahead = 25; % lookahead distance for path following
uav.yaw = 0;
uav.pitch = 0;
uav.roll = 0;

%% Simulation Parameters
dt = 0.6; % time step
simTime = 0;
maxSimTime = 20; % 20 seconds as requested
trajectoryHistory = uav.pos;

%% Visualization Setup
fig = figure('Position', [100, 100, 1920, 1080], 'Color', [0.95 0.95 0.95]);
ax = axes('Parent', fig, 'Color', [0.7 0.85 0.95]);
hold(ax, 'on');
grid(ax, 'on');
view(ax, 3);
axis(ax, [xLim yLim zLim]);
xlabel(ax, 'X (m)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel(ax, 'Y (m)', 'FontSize', 12, 'FontWeight', 'bold');
zlabel(ax, 'Z (m)', 'FontSize', 12, 'FontWeight', 'bold');
title(ax, 'UAV Path Planning & Trajectory Tracking in Urban Environment', ...
      'FontSize', 14, 'FontWeight', 'bold');

% Add lighting
light('Position', [250, 250, 300], 'Style', 'infinite');
light('Position', [-100, -100, 200], 'Style', 'infinite');
lighting gouraud;
material dull;

% Draw ground with grass texture
drawGrass(ax, xLim, yLim);

% Draw roads
drawRoads(ax, roads);

% Draw trees
drawTrees(ax, trees);

% Draw buildings
drawRealisticBuildings(ax, buildings);

% Draw vehicles
vehicleHandles = drawVehicles(ax, vehicles);

% Draw path
plot3(ax, smoothPath(:,1), smoothPath(:,2), smoothPath(:,3), ...
      'g--', 'LineWidth', 3, 'DisplayName', 'Planned Path');

% Draw start and goal
plot3(ax, startPos(1), startPos(2), startPos(3), ...
      'go', 'MarkerSize', 20, 'MarkerFaceColor', 'g', 'LineWidth', 2, ...
      'DisplayName', 'Start');
plot3(ax, goalPos(1), goalPos(2), goalPos(3), ...
      'r^', 'MarkerSize', 20, 'MarkerFaceColor', 'r', 'LineWidth', 2, ...
      'DisplayName', 'Goal');

% Create UAV model
[uavModel, ~] = createRealisticUAV();
uavHandle = hgtransform('Parent', ax);

for i = 1:length(uavModel)
    set(uavModel{i}, 'Parent', uavHandle);
end

% Position UAV at start
set(uavHandle, 'Matrix', makehgtform('translate', uav.pos));

% Trajectory history
trajLine = plot3(ax, uav.pos(1), uav.pos(2), uav.pos(3), ...
                 'b-', 'LineWidth', 3, 'DisplayName', 'Actual Trajectory');

% Add legend
h_legend = legend(ax, 'Planned Path', 'Start', 'Goal', 'Actual Trajectory', ...
                  'Location', 'northeast', 'FontSize', 10);
set(h_legend, 'AutoUpdate', 'off');

% Add information panel
infoPanel = annotation('textbox', [0.02, 0.85, 0.15, 0.12], ...
    'String', '', 'FitBoxToText', 'off', 'BackgroundColor', 'w', ...
    'EdgeColor', 'k', 'FontSize', 10, 'FontWeight', 'bold');

%% Main Simulation Loop
currentWaypoint = 2;
disp('Starting UAV simulation with video recording...');
frameCount = 0;

while simTime < maxSimTime
    % Check if goal reached
    distToGoal = norm(uav.pos - goalPos);
    if distToGoal < 10
        disp('Goal reached!');
        break;
    end
    
    % Find current target waypoint
    [targetPos, currentWaypoint] = getTargetWaypoint(uav.pos, smoothPath, ...
                                                      currentWaypoint, uav.lookahead);
    
    % Calculate desired velocity
    desiredDir = targetPos - uav.pos;
    distToTarget = norm(desiredDir);
    
    if distToTarget > 0
        desiredDir = desiredDir / distToTarget;
    end
    
    desiredVel = desiredDir * uav.maxSpeed;
    
    % Apply acceleration limits
    velError = desiredVel - uav.vel;
    accel = velError / dt;
    accelMag = norm(accel);
    
    if accelMag > uav.maxAccel
        accel = accel / accelMag * uav.maxAccel;
    end
    
    % Update velocity and position
    uav.vel = uav.vel + accel * dt;
    speed = norm(uav.vel);
    if speed > uav.maxSpeed
        uav.vel = uav.vel / speed * uav.maxSpeed;
    end
    
    uav.pos = uav.pos + uav.vel * dt;
    
    % Update UAV orientation
    if norm(uav.vel) > 0.1
        uav.yaw = atan2(uav.vel(2), uav.vel(1));
        uav.pitch = -asin(uav.vel(3) / norm(uav.vel)) * 0.3;
        
        velDir = uav.vel(1:2) / norm(uav.vel(1:2));
        accelDir = accel(1:2);
        if norm(accelDir) > 0.1
            accelDir = accelDir / norm(accelDir);
            crossProd = velDir(1)*accelDir(2) - velDir(2)*accelDir(1);
            uav.roll = crossProd * 0.3;
        else
            uav.roll = uav.roll * 0.9;
        end
    end
    
    % Store trajectory
    trajectoryHistory = [trajectoryHistory; uav.pos];
    
    % Update vehicles
    vehicles = updateVehicles(vehicles, dt, roads);
    
    % Update visualization
    if ishandle(uavHandle)
        T = makehgtform('translate', uav.pos) * ...
            makehgtform('zrotate', uav.yaw) * ...
            makehgtform('yrotate', uav.pitch) * ...
            makehgtform('xrotate', uav.roll);
        set(uavHandle, 'Matrix', T);
    end
    
    % Update trajectory
    set(trajLine, 'XData', trajectoryHistory(:,1), ...
                  'YData', trajectoryHistory(:,2), ...
                  'ZData', trajectoryHistory(:,3));
    
    % Update vehicles
    for i = 1:numVehicles
        if ishandle(vehicleHandles(i))
            set(vehicleHandles(i), 'XData', vehicles(i,1), ...
                'YData', vehicles(i,2), 'ZData', vehicles(i,3));
        end
    end
    
    % Update info panel
    infoStr = sprintf(['Time: %.1f s\n' ...
                      'Position: [%.1f, %.1f, %.1f]\n' ...
                      'Speed: %.1f m/s\n' ...
                      'Distance to Goal: %.1f m'], ...
                      simTime, uav.pos(1), uav.pos(2), uav.pos(3), ...
                      norm(uav.vel), distToGoal);
    set(infoPanel, 'String', infoStr);
    
    drawnow;
    
    % Capture frame for video (at 30 fps)
    frame = getframe(fig);
    writeVideo(v, frame);
    frameCount = frameCount + 1;
    
    simTime = simTime + dt;
end

% Close video file
close(v);

disp(['Simulation completed in ', num2str(simTime), ' seconds']);
disp(['Total distance traveled: ', num2str(calculatePathLength(trajectoryHistory)), ' meters']);
disp(['Video saved as: ', videoFile]);
disp(['Total frames: ', num2str(frameCount)]);

%% Helper Functions

function drawGrass(ax, xLim, yLim)
    % Draw grass ground with texture
    [X, Y] = meshgrid(linspace(xLim(1), xLim(2), 50), ...
                      linspace(yLim(1), yLim(2), 50));
    Z = zeros(size(X));
    
    % Create grass-like texture
    C = 0.3 + 0.1 * sin(X/10) .* cos(Y/10) + 0.05 * rand(size(X));
    
    surf(ax, X, Y, Z, C, 'FaceColor', 'interp', ...
         'EdgeColor', 'none', 'FaceAlpha', 0.95);
    colormap(ax, [linspace(0.2, 0.4, 64)', linspace(0.4, 0.6, 64)', linspace(0.1, 0.3, 64)']);
end

function trees = generateTrees(numTrees, xLim, yLim, buildings, roads)
    % Generate trees avoiding buildings and roads
    trees = zeros(numTrees, 3);
    count = 0;
    
    while count < numTrees
        x = rand * (xLim(2) - xLim(1)) + xLim(1);
        y = rand * (yLim(2) - yLim(1)) + yLim(1);
        
        % Check if not on road or building
        validPos = true;
        
        % Check buildings
        for i = 1:length(buildings)
            b = buildings{i};
            if abs(x - b.x) < (b.width/2 + 20) && abs(y - b.y) < (b.depth/2 + 20)
                validPos = false;
                break;
            end
        end
        
        % Check roads
        if validPos
            for i = 1:size(roads.segments, 1)
                seg = roads.segments(i, :);
                if abs(x - seg(1)) < 15 && y >= min(seg(2), seg(4)) && y <= max(seg(2), seg(4))
                    validPos = false;
                    break;
                end
                if abs(y - seg(2)) < 15 && x >= min(seg(1), seg(3)) && x <= max(seg(1), seg(3))
                    validPos = false;
                    break;
                end
            end
        end
        
        if validPos
            count = count + 1;
            trees(count, :) = [x, y, 0];
        end
    end
end

function drawTrees(ax, trees)
    % Draw simple trees
    for i = 1:size(trees, 1)
        x = trees(i, 1);
        y = trees(i, 2);
        
        % Tree trunk
        [Xt, Yt, Zt] = cylinder(0.8, 12);
        Zt = Zt * 8;
        Xt = Xt + x;
        Yt = Yt + y;
        
        surf(ax, Xt, Yt, Zt, 'FaceColor', [0.4 0.25 0.15], ...
             'EdgeColor', 'none', 'FaceAlpha', 0.9);
        
        % Tree crown
        [Xc, Yc, Zc] = sphere(15);
        Xc = Xc * 4 + x;
        Yc = Yc * 4 + y;
        Zc = Zc * 5 + 10;
        
        surf(ax, Xc, Yc, Zc, 'FaceColor', [0.2 0.6 0.2], ...
             'EdgeColor', 'none', 'FaceAlpha', 0.85);
    end
end

function buildings = generateRealisticBuildings(numBuildings, xLim, yLim, zLim)
    buildings = cell(numBuildings, 1);
    
    for i = 1:numBuildings
        x = rand * (xLim(2) - xLim(1) - 100) + xLim(1) + 50;
        y = rand * (yLim(2) - yLim(1) - 100) + yLim(1) + 50;
        z = 0;
        width = 30 + rand * 40;
        depth = 30 + rand * 40;
        height = 50 + rand * 140;
        type = randi([0, 2]);
        
        buildings{i} = struct('x', x, 'y', y, 'z', z, ...
                             'width', width, 'depth', depth, 'height', height, ...
                             'type', type);
    end
end

function drawRealisticBuildings(ax, buildings)
    for i = 1:length(buildings)
        b = buildings{i};
        
        switch b.type
            case 0
                baseColor = [0.6 0.7 0.85];
            case 1
                baseColor = [0.85 0.75 0.6];
            case 2
                baseColor = [0.65 0.65 0.7];
        end
        
        vertices = [
            b.x-b.width/2, b.y-b.depth/2, b.z;
            b.x+b.width/2, b.y-b.depth/2, b.z;
            b.x+b.width/2, b.y+b.depth/2, b.z;
            b.x-b.width/2, b.y+b.depth/2, b.z;
            b.x-b.width/2, b.y-b.depth/2, b.z+b.height;
            b.x+b.width/2, b.y-b.depth/2, b.z+b.height;
            b.x+b.width/2, b.y+b.depth/2, b.z+b.height;
            b.x-b.width/2, b.y+b.depth/2, b.z+b.height;
        ];
        
        faces = [
            1, 2, 6, 5;
            2, 3, 7, 6;
            3, 4, 8, 7;
            4, 1, 5, 8;
            5, 6, 7, 8;
        ];
        
        patch(ax, 'Vertices', vertices, 'Faces', faces, ...
              'FaceColor', baseColor, 'FaceAlpha', 0.9, ...
              'EdgeColor', 'k', 'LineWidth', 0.8);
        
        if b.type == 0 || b.type == 1
            drawWindows(ax, b);
        end
    end
end

function drawWindows(ax, b)
    windowColor = [0.3 0.4 0.6];
    numFloors = max(1, round(b.height / 8));
    windowsPerFloor = max(1, round(max(b.width, b.depth) / 6));
    
    for floor = 1:numFloors
        floorHeight = b.z + (floor - 0.5) * (b.height / numFloors);
        
        for win = 1:windowsPerFloor
            winX = b.x - b.width/2 + win * (b.width / (windowsPerFloor + 1));
            winVertices = [
                winX-1, b.y-b.depth/2-0.5, floorHeight-1.5;
                winX+1, b.y-b.depth/2-0.5, floorHeight-1.5;
                winX+1, b.y-b.depth/2-0.5, floorHeight+1.5;
                winX-1, b.y-b.depth/2-0.5, floorHeight+1.5;
            ];
            
            patch(ax, 'Vertices', winVertices, 'Faces', [1 2 3 4], ...
                  'FaceColor', windowColor, 'EdgeColor', 'none', 'FaceAlpha', 0.8);
        end
    end
end

function roads = generateRoadNetwork(xLim, yLim)
    roadWidth = 20;
    numRoadsX = 5;
    numRoadsY = 5;
    
    roads = struct('segments', []);
    segments = [];
    
    for i = 1:numRoadsX
        y = yLim(1) + i * (yLim(2) - yLim(1)) / (numRoadsX + 1);
        segments = [segments; xLim(1), y, xLim(2), y, roadWidth];
    end
    
    for i = 1:numRoadsY
        x = xLim(1) + i * (xLim(2) - xLim(1)) / (numRoadsY + 1);
        segments = [segments; x, yLim(1), x, yLim(2), roadWidth];
    end
    
    roads.segments = segments;
end

function drawRoads(ax, roads)
    roadColor = [0.2 0.2 0.25];
    lineColor = [0.9 0.9 0.3];
    
    for i = 1:size(roads.segments, 1)
        seg = roads.segments(i, :);
        x1 = seg(1); y1 = seg(2);
        x2 = seg(3); y2 = seg(4);
        width = seg(5);
        
        if abs(x1 - x2) < 1
            vertices = [
                x1-width/2, y1, 0.1;
                x1+width/2, y1, 0.1;
                x2+width/2, y2, 0.1;
                x2-width/2, y2, 0.1;
            ];
            plot3(ax, [x1, x2], [y1, y2], [0.2, 0.2], ...
                  'Color', lineColor, 'LineWidth', 1.5, 'LineStyle', '--');
        else
            vertices = [
                x1, y1-width/2, 0.1;
                x2, y1-width/2, 0.1;
                x2, y1+width/2, 0.1;
                x1, y1+width/2, 0.1;
            ];
            plot3(ax, [x1, x2], [y1, y2], [0.2, 0.2], ...
                  'Color', lineColor, 'LineWidth', 1.5, 'LineStyle', '--');
        end
        
        patch(ax, 'Vertices', vertices, 'Faces', [1 2 3 4], ...
              'FaceColor', roadColor, 'EdgeColor', 'none', 'FaceAlpha', 0.95);
    end
end

function vehicles = generateVehicles(numVehicles, roads, xLim, yLim)
    vehicles = zeros(numVehicles, 5);
    
    for i = 1:numVehicles
        segIdx = randi(size(roads.segments, 1));
        seg = roads.segments(segIdx, :);
        
        t = rand;
        x = seg(1) + t * (seg(3) - seg(1));
        y = seg(2) + t * (seg(4) - seg(2));
        z = 2;
        
        speed = 5 + rand * 10;
        vx = (seg(3) - seg(1)) / norm([seg(3)-seg(1), seg(4)-seg(2)]) * speed;
        vy = (seg(4) - seg(2)) / norm([seg(3)-seg(1), seg(4)-seg(2)]) * speed;
        
        vehicles(i, :) = [x, y, z, vx, vy];
    end
end

function handles = drawVehicles(ax, vehicles)
    handles = gobjects(size(vehicles, 1), 1);
    
    for i = 1:size(vehicles, 1)
        handles(i) = plot3(ax, vehicles(i,1), vehicles(i,2), vehicles(i,3), ...
                          'rs', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
    end
end

function vehicles = updateVehicles(vehicles, dt, roads)
    for i = 1:size(vehicles, 1)
        vehicles(i, 1) = vehicles(i, 1) + vehicles(i, 4) * dt;
        vehicles(i, 2) = vehicles(i, 2) + vehicles(i, 5) * dt;
        
        if vehicles(i, 1) < 0 || vehicles(i, 1) > 500 || ...
           vehicles(i, 2) < 0 || vehicles(i, 2) > 500
            segIdx = randi(size(roads.segments, 1));
            seg = roads.segments(segIdx, :);
            
            vehicles(i, 1) = seg(1);
            vehicles(i, 2) = seg(2);
            
            speed = 5 + rand * 10;
            vx = (seg(3) - seg(1)) / norm([seg(3)-seg(1), seg(4)-seg(2)]) * speed;
            vy = (seg(4) - seg(2)) / norm([seg(3)-seg(1), seg(4)-seg(2)]) * speed;
            vehicles(i, 4) = vx;
            vehicles(i, 5) = vy;
        end
    end
end

function [model, parts] = createRealisticUAV()
    model = {};
    parts = struct();
    
    % Simplified UAV for performance
    [X, Y, Z] = ellipsoid(0, 0, 0, 5, 4, 2, 20);
    body = surf(X, Y, Z, 'FaceColor', [0.2 0.2 0.25], ...
                'EdgeColor', 'none', 'FaceAlpha', 0.9);
    model{end+1} = body;
    
    % Arms and rotors
    armLength = 9;
    armAngles = [45, 135, 225, 315] * pi/180;
    
    for i = 1:4
        angle = armAngles(i);
        
        [Xa, Ya, Za] = cylinder(0.5, 15);
        Za = Za * armLength;
        Xr = Xa * cos(angle) - Ya * sin(angle);
        Yr = Xa * sin(angle) + Ya * cos(angle);
        Zr = Za - armLength/2;
        
        arm = surf(Xr, Yr, Zr, 'FaceColor', [0.25 0.25 0.28], ...
                   'EdgeColor', 'none', 'FaceAlpha', 0.95);
        model{end+1} = arm;
        
        % Propeller
        motorX = armLength * cos(angle);
        motorY = armLength * sin(angle);
        
        [Xp, Yp, Zp] = cylinder(3, 20);
        Zp = Zp * 0.3 + 2;
        Xp = Xp + motorX;
        Yp = Yp + motorY;
        
        prop = surf(Xp, Yp, Zp, 'FaceColor', [0.9 0.2 0.2], ...
                    'EdgeColor', 'none', 'FaceAlpha', 0.7);
        model{end+1} = prop;
    end
    
    parts.body = body;
end

function [path, tree] = rrtStar(start, goal, buildings, maxIter, stepSize, ...
                                goalRadius, searchRadius, xLim, yLim, zLim)
    tree.vertices = start;
    tree.edges = [];
    tree.costs = 0;
    
    buildingArray = zeros(length(buildings), 6);
    for i = 1:length(buildings)
        b = buildings{i};
        buildingArray(i,:) = [b.x, b.y, b.z, b.width, b.depth, b.height];
    end
    
    for iter = 1:maxIter
        if rand < 0.1
            randPoint = goal;
        else
            randPoint = [rand*(xLim(2)-xLim(1))+xLim(1), ...
                        rand*(yLim(2)-yLim(1))+yLim(1), ...
                        rand*(zLim(2)-zLim(1))+zLim(1)];
        end
        
        distances = vecnorm(tree.vertices - randPoint, 2, 2);
        [~, nearestIdx] = min(distances);
        nearestVertex = tree.vertices(nearestIdx, :);
        
        direction = randPoint - nearestVertex;
        distance = norm(direction);
        if distance > stepSize
            newPoint = nearestVertex + (direction/distance) * stepSize;
        else
            newPoint = randPoint;
        end
        
        if ~checkCollision(nearestVertex, newPoint, buildingArray)
            distances = vecnorm(tree.vertices - newPoint, 2, 2);
            nearbyIndices = find(distances < searchRadius);
            
            minCost = inf;
            bestParent = nearestIdx;
            
            for i = nearbyIndices'
                if ~checkCollision(tree.vertices(i,:), newPoint, buildingArray)
                    cost = tree.costs(i) + norm(tree.vertices(i,:) - newPoint);
                    if cost < minCost
                        minCost = cost;
                        bestParent = i;
                    end
                end
            end
            
            tree.vertices = [tree.vertices; newPoint];
            tree.edges = [tree.edges; bestParent, size(tree.vertices, 1)];
            tree.costs = [tree.costs; minCost];
            
            if norm(newPoint - goal) < goalRadius
                tree.vertices = [tree.vertices; goal];
                tree.edges = [tree.edges; size(tree.vertices, 1)-1, size(tree.vertices, 1)];
                tree.costs = [tree.costs; minCost + norm(newPoint - goal)];
                break;
            end
        end
    end
    
    path = extractPath(tree, goal);
end

function collision = checkCollision(p1, p2, obstacles)
    collision = false;
    numPoints = 20;
    
    for i = 1:size(obstacles, 1)
        x = obstacles(i, 1);
        y = obstacles(i, 2);
        z = obstacles(i, 3);
        w = obstacles(i, 4);
        d = obstacles(i, 5);
        h = obstacles(i, 6);
        
        for t = linspace(0, 1, numPoints)
            point = p1 + t * (p2 - p1);
            
            margin = 10;
            if point(1) >= x-w/2-margin && point(1) <= x+w/2+margin && ...
               point(2) >= y-d/2-margin && point(2) <= y+d/2+margin && ...
               point(3) >= z && point(3) <= z+h+margin
                collision = true;
                return;
            end
        end
    end
end

function path = extractPath(tree, goal)
    path = goal;
    distances = vecnorm(tree.vertices - goal, 2, 2);
    [~, currentIdx] = min(distances);
    
    while currentIdx ~= 1
        path = [tree.vertices(currentIdx, :); path];
        parentIdx = find(tree.edges(:, 2) == currentIdx, 1);
        if isempty(parentIdx)
            break;
        end
        currentIdx = tree.edges(parentIdx, 1);
    end
    
    path = [tree.vertices(1, :); path];
end

function smoothPath = smoothTrajectory(path, numInterp)
    % smoothTrajectory - simple spline interpolation between path waypoints
    % path: Nx3 matrix of waypoints
    % numInterp: number of interpolation steps between every pair of waypoints
    %
    % Returns smoothPath: Mx3 matrix of interpolated positions

    if size(path, 1) < 3 || numInterp <= 1
        smoothPath = path;
        return;
    end

    n = size(path, 1);
    t = 1:n;
    % create denser parameterization: (n-1)*numInterp + 1 points total
    tq = linspace(1, n, (n - 1) * numInterp + 1);

    smoothPath = zeros(length(tq), 3);
    for dim = 1:3
        % use cubic spline interpolation for smoothness
        smoothPath(:, dim) = spline(t, path(:, dim), tq);
    end

    % keep Z within bounds (optional) - clamp to non-negative altitude
    smoothPath(:,3) = max(smoothPath(:,3), 0);
end

function L = calculatePathLength(traj)
    % calculatePathLength - computes cumulative Euclidean path length
    % traj: Mx3 matrix of positions
    if size(traj, 1) < 2
        L = 0;
        return;
    end
    diffs = diff(traj, 1, 1);
    segLengths = sqrt(sum(diffs.^2, 2));
    L = sum(segLengths);
end

function [targetPos, currentWaypoint] = getTargetWaypoint(pos, path, currentWaypoint, lookahead)
    % getTargetWaypoint - returns a point along the path at approximately
    % the lookahead distance from the UAV position, and updates currentWaypoint.
    %
    % pos: 1x3 current UAV position
    % path: Nx3 smooth path
    % currentWaypoint: current index into path (starting search here)
    % lookahead: scalar lookahead distance
    %
    % Returns:
    %   targetPos: 1x3 target position to aim at
    %   currentWaypoint: updated index (next segment index to start from)

    N = size(path, 1);
    if N == 0
        targetPos = pos;
        return;
    end

    % clamp currentWaypoint to [1, N]
    currentWaypoint = max(1, min(currentWaypoint, N));

    % Find a sensible start index: the closest path waypoint at or after currentWaypoint-1
    % but it's robust if currentWaypoint is far ahead/behind
    searchIdx = currentWaypoint;
    % If currentWaypoint > 1, consider starting from currentWaypoint-1 so segment is valid
    if searchIdx > 1
        searchIdx = searchIdx - 1;
    end

    % Distance from current UAV position to the start point on path
    startPoint = path(searchIdx, :);
    distAccum = norm(pos - startPoint);

    % If we already exceed lookahead from pos to this start point, choose startPoint
    if distAccum >= lookahead
        targetPos = startPoint;
        currentWaypoint = searchIdx;
        return;
    end

    % Walk along path segments accumulating distance until reach lookahead
    targetPos = path(end, :); % default target is final waypoint
    for j = searchIdx:(N - 1)
        segStart = path(j, :);
        segEnd = path(j + 1, :);
        segLen = norm(segEnd - segStart);

        if distAccum + segLen >= lookahead
            % target lies on this segment
            remain = lookahead - distAccum;
            if segLen == 0
                frac = 0;
            else
                frac = remain / segLen;
            end
            targetPos = segStart + frac * (segEnd - segStart);
            currentWaypoint = j + 1;
            return;
        else
            distAccum = distAccum + segLen;
        end
    end

    % If lookahead goes beyond path end, return last waypoint and set index to N
    targetPos = path(end, :);
    currentWaypoint = N;
end
