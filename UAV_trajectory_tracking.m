clear; close all; clc;
videoFile = 'UAV_Simulation.mp4';
v = VideoWriter(videoFile, 'Motion JPEG AVI');
videoFile = 'UAV_Simulation.avi';
v.FrameRate = 05;
v.Quality = 95;
open(v);

% Define workspace boundaries
xLim = [0 500];
yLim = [0 500];
zLim = [0 200];
%obstacles
numBuildings = 12;
buildings = generateRealisticBuildings(numBuildings, xLim, yLim, zLim);

% Generate road network
roads = generateRoadNetwork(xLim, yLim);

% Generate vehicles on roads
numVehicles = 10;
vehicles = generateVehicles(numVehicles, roads, xLim, yLim);
% Generate trees
numTrees = 40;
trees = generateTrees(numTrees, xLim, yLim, buildings, roads);
% Define start and goal positions
startPos = [50, 50, 100];
goalPos = [450, 450, 120];

%% Path Planning using RRT*
maxIterations = 3000;
stepSize = 20;
goalRadius = 30;
searchRadius = 50;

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
uav.yaw = 0; % yaw angle
uav.pitch = 0; % pitch angle
uav.roll = 0; % roll angle

%% Simulation Parameters
dt = 0.5; % time step
simTime = 0;
maxSimTime = 200;
trajectoryHistory = uav.pos;

%% Visualization Setup
fig = figure('Position', [100, 100, 1400, 900], 'Color', [0.95 0.95 0.95]);
ax = axes('Parent', fig, 'Color', [0.7 0.85 0.95]); % Sky blue background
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

% Draw ground plane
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

% Create UAV 
[uavModel, uavParts] = createRealisticUAV();
uavHandle = hgtransform('Parent', ax);

% Store handle properly
setappdata(uavHandle, 'graphics_objects', uavModel);

for i = 1:length(uavModel)
    set(uavModel{i}, 'Parent', uavHandle);
end

% Position UAV at start
set(uavHandle, 'Matrix', makehgtform('translate', uav.pos));

% Trajectory history
trajLine = plot3(ax, uav.pos(1), uav.pos(2), uav.pos(3), ...
                 'b-', 'LineWidth', 3, 'DisplayName', 'Actual Trajectory');

% Add legend - limit entries to avoid warning
h_legend = legend(ax, 'Ground', 'Planned Path', 'Start', 'Goal', 'Actual Trajectory', ...
                  'Location', 'northeast', 'FontSize', 10);
set(h_legend, 'AutoUpdate', 'off'); % Prevent auto-update to avoid too many entries

% Add information panel
infoPanel = annotation('textbox', [0.02, 0.85, 0.15, 0.12], ...
    'String', '', 'FitBoxToText', 'off', 'BackgroundColor', 'w', ...
    'EdgeColor', 'k', 'FontSize', 10, 'FontWeight', 'bold');

%% Main Simulation Loop
currentWaypoint = 2; % Start from second waypoint
disp('Starting UAV simulation...');

while simTime < maxSimTime
    % Check if goal reached
    distToGoal = norm(uav.pos - goalPos);
    if distToGoal < 10
        disp('Goal reached!');
        break;
    end
    
    % Find current target waypoint using lookahead
    [targetPos, currentWaypoint] = getTargetWaypoint(uav.pos, smoothPath, ...
                                                      currentWaypoint, uav.lookahead);
    
    % Calculate desired velocity (Pure Pursuit)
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
    
    % Limit speed
    speed = norm(uav.vel);
    if speed > uav.maxSpeed
        uav.vel = uav.vel / speed * uav.maxSpeed;
    end
    
    % Update position
    uav.pos = uav.pos + uav.vel * dt;
    
    % Update UAV orientation
    if norm(uav.vel) > 0.1
        uav.yaw = atan2(uav.vel(2), uav.vel(1));
        uav.pitch = -asin(uav.vel(3) / norm(uav.vel)) * 0.3;
        
        % Calculate roll based on turning
        velDir = uav.vel(1:2) / norm(uav.vel(1:2));
        accelDir = accel(1:2);
        if norm(accelDir) > 0.1
            accelDir = accelDir / norm(accelDir);
            crossProd = velDir(1)*accelDir(2) - velDir(2)*accelDir(1);
            uav.roll = crossProd * 0.3;
        else
            uav.roll = uav.roll * 0.9; % Damping
        end
    end
    
    % Store trajectory
    trajectoryHistory = [trajectoryHistory; uav.pos];
    
    % Update vehicles (simple animation)
    vehicles = updateVehicles(vehicles, dt, roads);
    
    % Update visualization (every 3 steps for performance)
    if mod(round(simTime/dt), 3) == 0
        % Update UAV position and orientation
        if ishandle(uavHandle)
            T = makehgtform('translate', uav.pos) * ...
                makehgtform('zrotate', uav.yaw) * ...
                makehgtform('yrotate', uav.pitch) * ...
                makehgtform('xrotate', uav.roll);
            try
                set(uavHandle, 'Matrix', T);
            catch
                warning('UAV handle update failed');
            end
        end
        
        % Update trajectory
        set(trajLine, 'XData', trajectoryHistory(:,1), ...
                      'YData', trajectoryHistory(:,2), ...
                      'ZData', trajectoryHistory(:,3));
        
        % Update vehicles
        for i = 1:numVehicles
            set(vehicleHandles(i), 'XData', vehicles(i,1), ...
                'YData', vehicles(i,2), 'ZData', vehicles(i,3));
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
    end
     % Capture frame for video (at 30 fps)
     frameCount = 0;
    frame = getframe(fig);
    writeVideo(v, frame);
    frameCount = frameCount + 1;
    simTime = simTime + dt;
end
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
    % Generate realistic buildings with varying styles
    buildings = cell(numBuildings, 1);
    
    for i = 1:numBuildings
        x = rand * (xLim(2) - xLim(1) - 100) + xLim(1) + 50;
        y = rand * (yLim(2) - yLim(1) - 100) + yLim(1) + 50;
        z = 0;
        width = 25 + rand * 35;
        depth = 25 + rand * 35;
        height = 40 + rand * 130;
        
        % Building type (0=office, 1=residential, 2=commercial)
        type = randi([0, 2]);
        
        buildings{i} = struct('x', x, 'y', y, 'z', z, ...
                             'width', width, 'depth', depth, 'height', height, ...
                             'type', type);
    end
end

function drawRealisticBuildings(ax, buildings)
    % Draw realistic buildings with windows and details
    for i = 1:length(buildings)
        b = buildings{i};
        
        % Choose color based on type
        switch b.type
            case 0 % Office - Glass/Blue
                baseColor = [0.6 0.7 0.85];
            case 1 % Residential - Beige
                baseColor = [0.85 0.75 0.6];
            case 2 % Commercial - Gray
                baseColor = [0.65 0.65 0.7];
        end
        
        % Main building structure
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
        
        % Add windows
        if b.type == 0 || b.type == 1
            drawWindows(ax, b, baseColor);
        end
        
        % Add roof detail for some buildings
        if rand > 0.5
            drawRoof(ax, b);
        end
    end
end

function drawWindows(ax, b, ~)
    % Draw windows on building faces
    windowColor = [0.3 0.4 0.6];
    numFloors = round(b.height / 8);
    windowsPerFloor = round(max(b.width, b.depth) / 6);
    
    if numFloors < 1
        numFloors = 1;
    end
    if windowsPerFloor < 1
        windowsPerFloor = 1;
    end
    
    for floor = 1:numFloors
        floorHeight = b.z + (floor - 0.5) * (b.height / numFloors);
        
        % Front face windows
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

function drawRoof(ax, b)
    % Draw simple roof structure
    roofColor = [0.4 0.3 0.25];
    roofHeight = b.height + 3;
    
    vertices = [
        b.x-b.width/2-2, b.y-b.depth/2-2, b.z+b.height;
        b.x+b.width/2+2, b.y-b.depth/2-2, b.z+b.height;
        b.x+b.width/2+2, b.y+b.depth/2+2, b.z+b.height;
        b.x-b.width/2-2, b.y+b.depth/2+2, b.z+b.height;
        b.x, b.y, b.z+roofHeight;
    ];
    
    faces = [
        1, 2, 5;
        2, 3, 5;
        3, 4, 5;
        4, 1, 5;
    ];
    
    if rand > 0.7
        patch(ax, 'Vertices', vertices, 'Faces', faces, ...
              'FaceColor', roofColor, 'EdgeColor', 'k', 'LineWidth', 0.5);
    end
end

function roads = generateRoadNetwork(xLim, yLim)
    % Generate a simple grid road network
    roadWidth = 20;
    numRoadsX = 5;
    numRoadsY = 5;
    
    roads = struct('segments', []);
    segments = [];
    
    % Horizontal roads
    for i = 1:numRoadsX
        y = yLim(1) + i * (yLim(2) - yLim(1)) / (numRoadsX + 1);
        segments = [segments; xLim(1), y, xLim(2), y, roadWidth];
    end
    
    % Vertical roads
    for i = 1:numRoadsY
        x = xLim(1) + i * (xLim(2) - xLim(1)) / (numRoadsY + 1);
        segments = [segments; x, yLim(1), x, yLim(2), roadWidth];
    end
    
    roads.segments = segments;
end

function drawRoads(ax, roads)
    % Draw roads as dark gray rectangles
    roadColor = [0.2 0.2 0.25];
    lineColor = [0.9 0.9 0.3]; % Yellow lane markers
    
    for i = 1:size(roads.segments, 1)
        seg = roads.segments(i, :);
        x1 = seg(1); y1 = seg(2);
        x2 = seg(3); y2 = seg(4);
        width = seg(5);
        
        if abs(x1 - x2) < 1 % Vertical road
            vertices = [
                x1-width/2, y1, 0.1;
                x1+width/2, y1, 0.1;
                x2+width/2, y2, 0.1;
                x2-width/2, y2, 0.1;
            ];
            
            % Center line
            plot3(ax, [x1, x2], [y1, y2], [0.2, 0.2], ...
                  'Color', lineColor, 'LineWidth', 1.5, 'LineStyle', '--');
        else % Horizontal road
            vertices = [
                x1, y1-width/2, 0.1;
                x2, y1-width/2, 0.1;
                x2, y1+width/2, 0.1;
                x1, y1+width/2, 0.1;
            ];
            
            % Center line
            plot3(ax, [x1, x2], [y1, y2], [0.2, 0.2], ...
                  'Color', lineColor, 'LineWidth', 1.5, 'LineStyle', '--');
        end
        
        patch(ax, 'Vertices', vertices, 'Faces', [1 2 3 4], ...
              'FaceColor', roadColor, 'EdgeColor', 'none', 'FaceAlpha', 0.95);
    end
end

function vehicles = generateVehicles(numVehicles, roads, xLim, yLim)
    % Generate vehicles on roads
    vehicles = zeros(numVehicles, 5); % [x, y, z, vx, vy]
    
    for i = 1:numVehicles
        % Pick a random road segment
        segIdx = randi(size(roads.segments, 1));
        seg = roads.segments(segIdx, :);
        
        % Place vehicle randomly on road
        t = rand;
        x = seg(1) + t * (seg(3) - seg(1));
        y = seg(2) + t * (seg(4) - seg(2));
        z = 2; % Vehicle height above ground
        
        % Vehicle velocity along road
        speed = 5 + rand * 10; % 5-15 m/s
        vx = (seg(3) - seg(1)) / norm([seg(3)-seg(1), seg(4)-seg(2)]) * speed;
        vy = (seg(4) - seg(2)) / norm([seg(3)-seg(1), seg(4)-seg(2)]) * speed;
        
        vehicles(i, :) = [x, y, z, vx, vy];
    end
end

function handles = drawVehicles(ax, vehicles)
    % Draw vehicles with car-like appearance using 3D shapes
    handles = zeros(size(vehicles, 1), 1);
    
    for i = 1:size(vehicles, 1)
        % Create a car-like shape
        carLength = 4;
        carWidth = 2;
        carHeight = 1.5;
        
        x = vehicles(i, 1);
        y = vehicles(i, 2);
        z = vehicles(i, 3);
        
        % Calculate car orientation
        if norm([vehicles(i,4), vehicles(i,5)]) > 0
            carAngle = atan2(vehicles(i,5), vehicles(i,4));
        else
            carAngle = 0;
        end
        
        % Car body vertices (oriented)
        dx1 = carLength/2 * cos(carAngle) - carWidth/2 * sin(carAngle);
        dy1 = carLength/2 * sin(carAngle) + carWidth/2 * cos(carAngle);
        
        dx2 = carLength/2 * cos(carAngle) + carWidth/2 * sin(carAngle);
        dy2 = carLength/2 * sin(carAngle) - carWidth/2 * cos(carAngle);
        
        dx3 = -carLength/2 * cos(carAngle) + carWidth/2 * sin(carAngle);
        dy3 = -carLength/2 * sin(carAngle) - carWidth/2 * cos(carAngle);
        
        dx4 = -carLength/2 * cos(carAngle) - carWidth/2 * sin(carAngle);
        dy4 = -carLength/2 * sin(carAngle) + carWidth/2 * cos(carAngle);
        
        % Bottom vertices
        v1 = [x + dx1, y + dy1, z - carHeight/2];
        v2 = [x + dx2, y + dy2, z - carHeight/2];
        v3 = [x + dx3, y + dy3, z - carHeight/2];
        v4 = [x + dx4, y + dy4, z - carHeight/2];
        
        % Top vertices
        v5 = [x + dx1, y + dy1, z + carHeight/2];
        v6 = [x + dx2, y + dy2, z + carHeight/2];
        v7 = [x + dx3, y + dy3, z + carHeight/2];
        v8 = [x + dx4, y + dy4, z + carHeight/2];
        
        vertices = [v1; v2; v3; v4; v5; v6; v7; v8];
        
        % Define faces
        faces = [
            1, 2, 6, 5;  % Front
            2, 3, 7, 6;  % Right
            3, 4, 8, 7;  % Back
            4, 1, 5, 8;  % Left
            5, 6, 7, 8;  % Top
            1, 2, 3, 4;  % Bottom
        ];
        
        % Random car colors
        carColors = [
            0.8 0.1 0.1;  % Red
            0.1 0.3 0.8;  % Blue
            0.1 0.7 0.2;  % Green
            0.9 0.9 0.1;  % Yellow
            0.2 0.2 0.2;  % Black
            0.9 0.9 0.9;  % White
            0.6 0.6 0.6;  % Silver
        ];
        
        carColor = carColors(mod(i-1, size(carColors, 1)) + 1, :);
        
        % Draw car body
        handles(i) = patch('Vertices', vertices, 'Faces', faces, ...
                          'FaceColor', carColor, 'EdgeColor', 'k', ...
                          'LineWidth', 0.5, 'FaceAlpha', 0.9);
        
        % Add windshield (darker blue)
        windshieldVertices = [
            x + dx1*0.3, y + dy1*0.3, z + carHeight/2;
            x + dx2*0.3, y + dy2*0.3, z + carHeight/2;
            x + dx2*0.1, y + dy2*0.1, z + carHeight/2 + 0.3;
            x + dx1*0.1, y + dy1*0.1, z + carHeight/2 + 0.3;
        ];
        
        patch('Vertices', windshieldVertices, 'Faces', [1 2 3 4], ...
              'FaceColor', [0.2 0.3 0.5], 'EdgeColor', 'k', ...
              'LineWidth', 0.3, 'FaceAlpha', 0.7);
        
        % Add headlights (small yellow circles at front)
        headlightOffset = carWidth/3;
        
        [Xh, Yh, Zh] = sphere(8);
        Xh = Xh * 0.3;
        Yh = Yh * 0.3;
        Zh = Zh * 0.3;
        
        % Left headlight
        Xh1 = Xh + x + (carLength/2 + 0.2) * cos(carAngle) - headlightOffset * sin(carAngle);
        Yh1 = Yh + y + (carLength/2 + 0.2) * sin(carAngle) + headlightOffset * cos(carAngle);
        Zh1 = Zh + z;
        
        surf(Xh1, Yh1, Zh1, 'FaceColor', [1 1 0.8], 'EdgeColor', 'none', 'FaceAlpha', 0.9);
        
        % Right headlight
        Xh2 = Xh + x + (carLength/2 + 0.2) * cos(carAngle) + headlightOffset * sin(carAngle);
        Yh2 = Yh + y + (carLength/2 + 0.2) * sin(carAngle) - headlightOffset * cos(carAngle);
        Zh2 = Zh + z;
        
        surf(Xh2, Yh2, Zh2, 'FaceColor', [1 1 0.8], 'EdgeColor', 'none', 'FaceAlpha', 0.9);
    end
end

function vehicles = updateVehicles(vehicles, dt, roads)
    % Update vehicle positions
    for i = 1:size(vehicles, 1)
        % Update position
        vehicles(i, 1) = vehicles(i, 1) + vehicles(i, 4) * dt;
        vehicles(i, 2) = vehicles(i, 2) + vehicles(i, 5) * dt;
        
        % Respawn vehicle if it goes out of bounds
        if vehicles(i, 1) < 0 || vehicles(i, 1) > 500 || ...
           vehicles(i, 2) < 0 || vehicles(i, 2) > 500
            % Pick new random road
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
    % Create an ultra-realistic DJI-style quadcopter UAV model
    model = {};
    parts = struct();
    
    % Main body - aerodynamic shape
    bodyLength = 5;
    bodyWidth = 4;
    bodyHeight = 2;
    
    % Create main body using ellipsoid for smooth aerodynamic shape
    [X, Y, Z] = ellipsoid(0, 0, 0, bodyLength, bodyWidth, bodyHeight, 25);
    
    % Create realistic body texture with panel lines
    C = 0.15 + 0.1 * (sin(X*2) + cos(Y*2)) / 2;
    
    body = surf(X, Y, Z, C, 'FaceColor', 'interp', ...
                'EdgeColor', 'none', 'FaceAlpha', 0.95, ...
                'SpecularStrength', 0.5, 'DiffuseStrength', 0.6);
    colormap([linspace(0.1, 0.25, 64)', linspace(0.1, 0.25, 64)', linspace(0.15, 0.3, 64)']);
    model{end+1} = body;
    
    % Top cover with carbon fiber texture
    [Xt, Yt] = meshgrid(linspace(-bodyLength*0.8, bodyLength*0.8, 30), ...
                        linspace(-bodyWidth*0.8, bodyWidth*0.8, 30));
    Zt = bodyHeight + 0.3 + 0.2 * (1 - (Xt/bodyLength).^2 - (Yt/bodyWidth).^2);
    
    % Carbon fiber pattern
    Ct = 0.2 + 0.1 * (sin(Xt*5) .* cos(Yt*5));
    
    topCover = surf(Xt, Yt, Zt, Ct, 'FaceColor', 'interp', ...
                    'EdgeColor', 'none', 'FaceAlpha', 0.9);
    model{end+1} = topCover;
    
    % Add UAV logo/brand mark on top
    [Xl, Yl] = meshgrid(linspace(-1.5, 1.5, 15), linspace(-1.5, 1.5, 15));
    Zl = ones(size(Xl)) * (bodyHeight + 0.8);
    R_logo = sqrt(Xl.^2 + Yl.^2);
    Cl = double(R_logo < 1.3);
    
    % Add brand stripes
    Cl(abs(Xl) < 0.3) = 0.5;
    Cl(abs(Yl) < 0.3) = 0.5;
    
    logo = surf(Xl, Yl, Zl, Cl, 'FaceColor', 'interp', ...
                'EdgeColor', 'none', 'FaceAlpha', 0.95);
    model{end+1} = logo;
    
    % Arms - sleek hollow carbon fiber tubes
    armLength = 9;
    armAngles = [45, 135, 225, 315] * pi/180;
    
    for i = 1:4
        angle = armAngles(i);
        
        % Outer tube
        [Xa_out, Ya_out, Za_out] = cylinder([0.6, 0.5], 20);
        Za_out = Za_out * armLength;
        
        % Inner tube (hollow effect)
        [Xa_in, Ya_in, Za_in] = cylinder([0.45, 0.35], 20);
        Za_in = Za_in * armLength;
        
        % Rotate arms
        Xr_out = Xa_out * cos(angle) - Ya_out * sin(angle);
        Yr_out = Xa_out * sin(angle) + Ya_out * cos(angle);
        Zr_out = Za_out - armLength/2;
        
        % Create metallic texture
        Ca = 0.25 + 0.05 * Za_out / armLength;
        
        arm = surf(Xr_out, Yr_out, Zr_out, Ca, 'FaceColor', 'interp', ...
                   'EdgeColor', 'none', 'FaceAlpha', 0.95, ...
                   'SpecularStrength', 0.7);
        model{end+1} = arm;
        
        % Motor assembly at arm end
        motorX = armLength * cos(angle);
        motorY = armLength * sin(angle);
        motorZ = 0;
        
        % Motor housing - multi-part
        % Bottom part (wider)
        [Xm1, Ym1, Zm1] = cylinder([1.2, 1.1], 15);
        Zm1 = Zm1 * 1 - 1;
        
        % Top part (narrower)
        [Xm2, Ym2, Zm2] = cylinder([1.0, 0.9], 15);
        Zm2 = Zm2 * 1.5;
        
        % Combine and position
        Xm = [Xm1; Xm2] + motorX;
        Ym = [Ym1; Ym2] + motorY;
        Zm = [Zm1; Zm2] + motorZ;
        
        motor = surf(Xm, Ym, Zm, 'FaceColor', [0.35 0.35 0.4], ...
                     'EdgeColor', 'none', 'FaceAlpha', 0.95, ...
                     'SpecularStrength', 0.8);
        model{end+1} = motor;
        
        % Motor bell (top spinning part)
        [Xb, Yb, Zb] = cylinder([0.8, 0.9], 15);
        Zb = Zb * 0.8 + 1.5;
        Xb = Xb + motorX;
        Yb = Yb + motorY;
        Zb = Zb + motorZ;
        
        bell = surf(Xb, Yb, Zb, 'FaceColor', [0.6 0.1 0.1], ...
                    'EdgeColor', 'none', 'FaceAlpha', 0.9);
        model{end+1} = bell;
        
        % Propellers - realistic curved design
        bladeLength = 5;
        numBlades = 2;
        
        for j = 0:(numBlades-1)
            bladeAngle = j * (2*pi/numBlades);
            
            % Create curved blade profile
            t = linspace(0, 1, 15);
            r = bladeLength * t;
            
            % Blade twist (pitch)
            twist = 30 * (1 - t) * pi/180;
            
            % Blade coordinates
            blade_x = motorX + r .* cos(bladeAngle);
            blade_y = motorY + r .* sin(bladeAngle);
            blade_z_top = motorZ + 2.5 + 0.3 * sin(pi * t) .* cos(twist);
            blade_z_bot = motorZ + 2.3 + 0.3 * sin(pi * t) .* cos(twist);
            
            % Create blade surface
            blade_width = 0.4 * (1 - 0.5*t);
            
            for k = 1:length(t)-1
                % Top surface
                bx = [blade_x(k), blade_x(k+1), blade_x(k+1), blade_x(k)];
                by = [blade_y(k), blade_y(k+1), blade_y(k+1), blade_y(k)];
                bz = [blade_z_top(k), blade_z_top(k+1), blade_z_bot(k+1), blade_z_bot(k)];
                
                blade = fill3(bx, by, bz, [0.9 0.2 0.2], ...
                             'EdgeColor', 'k', 'LineWidth', 0.3, ...
                             'FaceAlpha', 0.85, 'SpecularStrength', 0.6);
                model{end+1} = blade;
            end
        end
        
        % Add propeller hub
        [Xh, Yh, Zh] = cylinder(0.4, 15);
        Zh = Zh * 0.5 + 2.3;
        Xh = Xh + motorX;
        Yh = Yh + motorY;
        Zh = Zh + motorZ;
        
        hub = surf(Xh, Yh, Zh, 'FaceColor', [0.15 0.15 0.18], ...
                   'EdgeColor', 'none', 'FaceAlpha', 0.95);
        model{end+1} = hub;
    end
    
    % Landing gear - retractable style
    gearPositions = [3.5, 3; 3.5, -3; -3.5, 3; -3.5, -3];
    
    for i = 1:4
        gearX = gearPositions(i, 1);
        gearY = gearPositions(i, 2);
        
        % Upper strut
        [Xg1, Yg1, Zg1] = cylinder([0.25, 0.2], 12);
        Zg1 = Zg1 * 2 - 2;
        Xg1 = Xg1 + gearX;
        Yg1 = Yg1 + gearY;
        
        strut1 = surf(Xg1, Yg1, Zg1, 'FaceColor', [0.2 0.2 0.25], ...
                      'EdgeColor', 'none', 'FaceAlpha', 0.95);
        model{end+1} = strut1;
        
        % Lower strut
        [Xg2, Yg2, Zg2] = cylinder([0.2, 0.25], 12);
        Zg2 = Zg2 * 1.5 - 3.5;
        Xg2 = Xg2 + gearX;
        Yg2 = Yg2 + gearY;
        
        strut2 = surf(Xg2, Yg2, Zg2, 'FaceColor', [0.2 0.2 0.25], ...
                      'EdgeColor', 'none', 'FaceAlpha', 0.95);
        model{end+1} = strut2;
        
        % Foot pad
        [Xf, Yf, Zf] = sphere(12);
        Xf = Xf * 0.5 + gearX;
        Yf = Yf * 0.5 + gearY;
        Zf = Zf * 0.3 - 3.5;
        
        foot = surf(Xf, Yf, Zf, 'FaceColor', [0.3 0.3 0.3], ...
                    'EdgeColor', 'none', 'FaceAlpha', 0.9);
        model{end+1} = foot;
    end
    
    % Gimbal and camera system
    % Gimbal mount
    [Xg, Yg, Zg] = cylinder([1, 0.8], 15);
    Zg = Zg * 1.2 - 2.5;
    
    gimbal = surf(Xg, Yg, Zg, 'FaceColor', [0.25 0.25 0.28], ...
                  'EdgeColor', 'none', 'FaceAlpha', 0.95);
    model{end+1} = gimbal;
    
    % Camera body
    [Xc, Yc, Zc] = ellipsoid(0, 0, -3.5, 1.8, 1.5, 1.2, 20);
    
    camera = surf(Xc, Yc, Zc, 'FaceColor', [0.15 0.15 0.18], ...
                  'EdgeColor', 'none', 'FaceAlpha', 0.95, ...
                  'SpecularStrength', 0.7);
    model{end+1} = camera;
    
    % Camera lens
    [Xl, Yl, Zl] = cylinder([0.7, 0.8], 20);
    Zl = Zl * 1.2 - 4;
    Yl = Yl + 1.2; % Offset forward
    
    lens = surf(Xl, Yl, Zl, 'FaceColor', [0.05 0.05 0.08], ...
                'EdgeColor', 'none', 'FaceAlpha', 0.95, ...
                'SpecularStrength', 0.9);
    model{end+1} = lens;
    
    % Lens glass element
    [Xlg, Ylg, Zlg] = cylinder(0.65, 20);
    Zlg = Zlg * 0.1 - 4.8;
    Ylg = Ylg + 1.2;
    
    glass = surf(Xlg, Ylg, Zlg, 'FaceColor', [0.1 0.15 0.25], ...
                 'EdgeColor', 'none', 'FaceAlpha', 0.7, ...
                 'SpecularStrength', 1.0);
    model{end+1} = glass;
    
    % Navigation lights
    % Front LED (green)
    [Xlf, Ylf, Zlf] = sphere(12);
    Xlf = Xlf * 0.4 + 4;
    Ylf = Ylf * 0.4;
    Zlf = Zlf * 0.4 + 0.5;
    
    ledFront = surf(Xlf, Ylf, Zlf, 'FaceColor', [0.2 1 0.3], ...
                    'EdgeColor', 'none', 'FaceAlpha', 0.95, ...
                    'SpecularStrength', 1.0);
    model{end+1} = ledFront;
    
    % Rear LED (red)
    [Xlr, Ylr, Zlr] = sphere(12);
    Xlr = Xlr * 0.4 - 4;
    Ylr = Ylr * 0.4;
    Zlr = Zlr * 0.4 + 0.5;
    
    ledRear = surf(Xlr, Ylr, Zlr, 'FaceColor', [1 0.2 0.2], ...
                   'EdgeColor', 'none', 'FaceAlpha', 0.95, ...
                   'SpecularStrength', 1.0);
    model{end+1} = ledRear;
    
    % Side status LEDs (blue)
    for side = [-1, 1]
        [Xls, Yls, Zls] = sphere(10);
        Xls = Xls * 0.3;
        Yls = Yls * 0.3 + side * 3.5;
        Zls = Zls * 0.3 + 1;
        
        ledSide = surf(Xls, Yls, Zls, 'FaceColor', [0.2 0.5 1], ...
                       'EdgeColor', 'none', 'FaceAlpha', 0.9);
        model{end+1} = ledSide;
    end
    
    % Antenna
    [Xa, Ya, Za] = cylinder([0.1, 0.08], 10);
    Za = Za * 2 + bodyHeight + 0.5;
    Xa = Xa - 2;
    
    antenna = surf(Xa, Ya, Za, 'FaceColor', [0.1 0.1 0.12], ...
                   'EdgeColor', 'none', 'FaceAlpha', 0.95);
    model{end+1} = antenna;
    
    parts.body = body;
end

function [path, tree] = rrtStar(start, goal, buildings, maxIter, stepSize, ...
                                goalRadius, searchRadius, xLim, yLim, zLim)
    % RRT* path planning algorithm
    tree.vertices = start;
    tree.edges = [];
    tree.costs = 0;
    
    % Convert buildings to simple array format for collision checking
    buildingArray = zeros(length(buildings), 6);
    for i = 1:length(buildings)
        b = buildings{i};
        buildingArray(i,:) = [b.x, b.y, b.z, b.width, b.depth, b.height];
    end
    
    for iter = 1:maxIter
        % Sample random point (bias towards goal)
        if rand < 0.1
            randPoint = goal;
        else
            randPoint = [rand*(xLim(2)-xLim(1))+xLim(1), ...
                        rand*(yLim(2)-yLim(1))+yLim(1), ...
                        rand*(zLim(2)-zLim(1))+zLim(1)];
        end
        
        % Find nearest vertex
        distances = vecnorm(tree.vertices - randPoint, 2, 2);
        [~, nearestIdx] = min(distances);
        nearestVertex = tree.vertices(nearestIdx, :);
        
        % Steer towards random point
        direction = randPoint - nearestVertex;
        distance = norm(direction);
        if distance > stepSize
            newPoint = nearestVertex + (direction/distance) * stepSize;
        else
            newPoint = randPoint;
        end
        
        % Check collision
        if ~checkCollision(nearestVertex, newPoint, buildingArray)
            % Find nearby vertices
            distances = vecnorm(tree.vertices - newPoint, 2, 2);
            nearbyIndices = find(distances < searchRadius);
            
            % Find best parent (minimum cost)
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
            
            % Add new vertex
            tree.vertices = [tree.vertices; newPoint];
            tree.edges = [tree.edges; bestParent, size(tree.vertices, 1)];
            tree.costs = [tree.costs; minCost];
            
            % Rewire tree
            newIdx = size(tree.vertices, 1);
            for i = nearbyIndices'
                if i ~= bestParent
                    newCost = tree.costs(newIdx) + norm(tree.vertices(i,:) - newPoint);
                    if newCost < tree.costs(i) && ~checkCollision(newPoint, tree.vertices(i,:), buildingArray)
                        % Update parent
                        oldEdgeIdx = find(tree.edges(:,2) == i);
                        tree.edges(oldEdgeIdx, 1) = newIdx;
                        tree.costs(i) = newCost;
                    end
                end
            end
            
            % Check if goal reached
            if norm(newPoint - goal) < goalRadius
                tree.vertices = [tree.vertices; goal];
                tree.edges = [tree.edges; newIdx, size(tree.vertices, 1)];
                tree.costs = [tree.costs; minCost + norm(newPoint - goal)];
                break;
            end
        end
    end
    
    % Extract path
    path = extractPath(tree, goal);
end

function collision = checkCollision(p1, p2, obstacles)
    % Check if line segment collides with any obstacle
    collision = false;
    numPoints = 20;
    
    for i = 1:size(obstacles, 1)
        x = obstacles(i, 1);
        y = obstacles(i, 2);
        z = obstacles(i, 3);
        w = obstacles(i, 4);
        d = obstacles(i, 5);
        h = obstacles(i, 6);
        
        % Check multiple points along the line
        for t = linspace(0, 1, numPoints)
            point = p1 + t * (p2 - p1);
            
            % Check if point is inside building (with safety margin)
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
    % Extract path from tree
    path = goal;
    
    % Find goal vertex
    distances = vecnorm(tree.vertices - goal, 2, 2);
    [~, currentIdx] = min(distances);
    
    % Backtrack to start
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
    % Smooth path using spline interpolation
    if size(path, 1) < 3
        smoothPath = path;
        return;
    end
    
    t = 1:size(path, 1);
    tq = linspace(1, size(path, 1), (size(path, 1)-1)*numInterp);
    
    smoothPath = [
        interp1(t, path(:,1), tq, 'pchip')', ...
        interp1(t, path(:,2), tq, 'pchip')', ...
        interp1(t, path(:,3), tq, 'pchip')'
    ];
end

function [targetPos, newWaypoint] = getTargetWaypoint(currentPos, path, currentWaypoint, lookahead)
    % Find target waypoint using lookahead distance
    targetPos = path(currentWaypoint, :);
    newWaypoint = currentWaypoint;
    
    for i = currentWaypoint:size(path, 1)
        dist = norm(currentPos - path(i, :));
        if dist >= lookahead
            targetPos = path(i, :);
            newWaypoint = i;
            return;
        end
    end
    
    % If no waypoint found, use last waypoint
    targetPos = path(end, :);
    newWaypoint = size(path, 1);
end

function updateVehicleGraphics(vehicleHandles, vehicles)
    % Update vehicle positions by redrawing (simplified for performance)
    % In a full implementation, each vehicle would be a hgtransform object
    % For now, we'll just update the main patch position
    for i = 1:size(vehicles, 1)
        if ishandle(vehicleHandles(i))
            try
                % Get current vertices
                verts = get(vehicleHandles(i), 'Vertices');
                if ~isempty(verts)
                    % Calculate offset from old position to new position
                    oldX = mean(verts(:, 1));
                    oldY = mean(verts(:, 2));
                    
                    newX = vehicles(i, 1);
                    newY = vehicles(i, 2);
                    newZ = vehicles(i, 3);
                    
                    % Update vertices
                    verts(:, 1) = verts(:, 1) + (newX - oldX);
                    verts(:, 2) = verts(:, 2) + (newY - oldY);
                    verts(:, 3) = verts(:, 3) + (newZ - mean(verts(:, 3)));
                    
                    set(vehicleHandles(i), 'Vertices', verts);
                end
            catch
                % If update fails, skip this vehicle
                continue;
            end
        end
    end
end

function length = calculatePathLength(path)
    % Calculate total path length
    length = 0;
    for i = 1:size(path, 1)-1
        length = length + norm(path(i+1, :) - path(i, :));
    end
end
