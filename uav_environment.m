clear; clc; close all;

%% Environment Parameters
citySize = 600; % City dimensions (m)
numBuildings = 20; % Number of buildings
roadWidth = 25; % Width of roads (m)
gridSpacing = 150; % Grid spacing for roads
numVehicles = 12; % Number of vehicles
numBirds = 8; % Number of birds

%% Create Figure
fig = figure('Name', 'UAV city environment','Position', [50 50 1400 900], 'Color', [0.53 0.81 0.98]);
ax = axes('Parent', fig);
hold(ax, 'on');
grid(ax, 'on');
view(ax, 3);

%% Create Sky 
set(ax, 'Color', [0.53 0.81 0.98]);

% Add sun
sunPos = [citySize*0.8, citySize*0.2, 400];
[sx, sy, sz] = sphere(30);
sunRadius = 40;
sunPlot = surf(ax, sx*sunRadius + sunPos(1), ...
               sy*sunRadius + sunPos(2), ...
               sz*sunRadius + sunPos(3), ...
               'FaceColor', [1 0.9 0.1], 'EdgeColor', 'none', ...
               'FaceAlpha', 0.95);

% Sun rays 
rayLength = 60;
numRays = 8;
for i = 1:numRays
    angle = (i-1) * 2*pi/numRays;
    x = [sunPos(1), sunPos(1) + rayLength*cos(angle)];
    y = [sunPos(2), sunPos(2) + rayLength*sin(angle)];
    z = [sunPos(3), sunPos(3)];
    plot3(ax, x, y, z, 'Color', [1 0.95 0.3], 'LineWidth', 3);
end

%% Generate Ground/Grass
groundColor = [0.4 0.7 0.3]; % Green grass
X_ground = [0 citySize citySize 0];
Y_ground = [0 0 citySize citySize];
Z_ground = [0 0 0 0];
patch(ax, X_ground, Y_ground, Z_ground, groundColor, ...
      'EdgeColor', 'none', 'FaceAlpha', 0.9);

%% Generate Road Network
roadColor = [0.25 0.25 0.25]; % Dark gray
roadHeight = 0.5;

roads = []; 

% Horizontal roads
for y = 0:gridSpacing:citySize
    X = [0 citySize citySize 0];
    Y = [y y y+roadWidth y+roadWidth];
    Z = [roadHeight roadHeight roadHeight roadHeight];
    patch(ax, X, Y, Z, roadColor, 'EdgeColor', 'none', 'FaceAlpha', 0.95);
    
    % Store road center line
    roads = [roads; [citySize/2, y+roadWidth/2, roadHeight, 1]]; 
end

% Vertical roads
for x = 0:gridSpacing:citySize
    X = [x x x+roadWidth x+roadWidth];
    Y = [0 citySize citySize 0];
    Z = [roadHeight roadHeight roadHeight roadHeight];
    patch(ax, X, Y, Z, roadColor, 'EdgeColor', 'none', 'FaceAlpha', 0.95);
    
    % Store road center line
    roads = [roads; [x+roadWidth/2, citySize/2, roadHeight, 2]]; 
end

% Add white lane markings
laneColor = [1 1 1];
dashLength = 8;
dashGap = 6;

% Horizontal lane markings
for y = 0:gridSpacing:citySize
    for x = 0:dashGap+dashLength:citySize
        if x+dashLength <= citySize
            X = [x x+dashLength x+dashLength x];
            Y = [y+roadWidth/2-1 y+roadWidth/2-1 y+roadWidth/2+1 y+roadWidth/2+1];
            Z = [roadHeight+0.1 roadHeight+0.1 roadHeight+0.1 roadHeight+0.1];
            patch(ax, X, Y, Z, laneColor, 'EdgeColor', 'none');
        end
    end
end

% Vertical lane markings
for x = 0:gridSpacing:citySize
    for y = 0:dashGap+dashLength:citySize
        if y+dashLength <= citySize
            X = [x+roadWidth/2-1 x+roadWidth/2+1 x+roadWidth/2+1 x+roadWidth/2-1];
            Y = [y y y+dashLength y+dashLength];
            Z = [roadHeight+0.1 roadHeight+0.1 roadHeight+0.1 roadHeight+0.1];
            patch(ax, X, Y, Z, laneColor, 'EdgeColor', 'none');
        end
    end
end

%% Generate Buildings
rng(123); 
buildingColors = [
    0.65 0.45 0.35;  % Brown
    0.35 0.35 0.65;  % Blue
    0.65 0.35 0.35;  % Red
    0.55 0.55 0.45;  % Beige
    0.45 0.65 0.55;  % Cyan
    0.75 0.75 0.65;  % Light tan
    0.55 0.45 0.55;  % Purple
    0.85 0.75 0.65;  % Sand
];

buildings = [];

for i = 1:numBuildings
    % Random building position 
    validPos = false;
    attempts = 0;
    while ~validPos && attempts < 50
        bx = rand * (citySize - 80) + 20;
        by = rand * (citySize - 80) + 20;
        
        % Check if on road
        onRoad = false;
        for rd = 0:gridSpacing:citySize
            if (abs(bx - rd) < roadWidth*1.5) || (abs(by - rd) < roadWidth*1.5)
                onRoad = true;
                break;
            end
        end
        
        if ~onRoad
            validPos = true;
        end
        attempts = attempts + 1;
    end
    
    if ~validPos
        continue;
    end
    
    % Random building dimensions
    bw = 25 + rand * 35; % Width
    bd = 25 + rand * 35; % Depth  
    bh = 30 + rand * 120; % Height
    
    % Select random color
    colorIdx = randi(size(buildingColors, 1));
    bColor = buildingColors(colorIdx, :);
    
    % Store building data
    buildings = [buildings; bx by bw bd bh];
    
    % Draw building with windows
    drawBuildingWithWindows(ax, bx, by, bw, bd, bh, bColor);
end

%% Add Vehicles on Roads
vehicleColors = [
    1 0 0;      % Red
    0 0 1;      % Blue
    1 1 0;      % Yellow
    0 1 0;      % Green
    1 0.5 0;    % Orange
    0.5 0 0.5;  % Purple
    0 1 1;      % Cyan
    1 0 1;      % Magenta
];

vehicles = [];

for i = 1:numVehicles
    % Select random road
    roadIdx = randi(size(roads, 1));
    roadType = roads(roadIdx, 4);
    
    if roadType == 1 % Horizontal road
        vx = rand * citySize;
        vy = roads(roadIdx, 2);
        direction = [1 0 0]; % Moving in x direction
    else % Vertical road
        vx = roads(roadIdx, 1);
        vy = rand * citySize;
        direction = [0 1 0]; % Moving in y direction
    end
    
    vz = roadHeight + 2;
    
    % Vehicle dimensions
    vLength = 8;
    vWidth = 4;
    vHeight = 3;
    
    % Random color
    vColor = vehicleColors(randi(size(vehicleColors, 1)), :);
    
    % Store vehicle data
    vehicles = [vehicles; vx vy vz vLength vWidth vHeight direction(1) direction(2) i];
    
    % Draw vehicle
    vHandle = drawVehicle(ax, vx, vy, vz, vLength, vWidth, vHeight, vColor);
end

%% Add Birds Flying
birdPositions = [];
birdHandles = [];

for i = 1:numBirds
    bx = rand * citySize;
    by = rand * citySize;
    bz = 80 + rand * 100;
    
    birdPositions = [birdPositions; bx by bz];
    
    % Simple bird representation (small dark object)
    [birdX, birdY, birdZ] = sphere(10);
    birdHandle = surf(ax, birdX*2 + bx, birdY*2 + by, birdZ*1 + bz, ...
                      'FaceColor', [0.1 0.1 0.1], 'EdgeColor', 'none', ...
                      'FaceAlpha', 0.8);
    birdHandles = [birdHandles; birdHandle];
end

%% Add Clouds
numClouds = 5;
for i = 1:numClouds
    cx = rand * citySize;
    cy = rand * citySize;
    cz = 200 + rand * 80;
    
    % Create fluffy cloud with multiple spheres
    cloudSize = 15 + rand * 10;
    for j = 1:5
        offsetX = (rand-0.5) * cloudSize;
        offsetY = (rand-0.5) * cloudSize;
        offsetZ = (rand-0.5) * cloudSize/2;
        
        [cloudX, cloudY, cloudZ] = sphere(15);
        surf(ax, cloudX*cloudSize*0.7 + cx + offsetX, ...
             cloudY*cloudSize*0.7 + cy + offsetY, ...
             cloudZ*cloudSize*0.5 + cz + offsetZ, ...
             'FaceColor', [1 1 1], 'EdgeColor', 'none', 'FaceAlpha', 0.7);
    end
end

%% Configure Axes
xlabel(ax, 'X (m)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel(ax, 'Y (m)', 'FontSize', 12, 'FontWeight', 'bold');
zlabel(ax, 'Z (m)', 'FontSize', 12, 'FontWeight', 'bold');

% ✅ UPDATED TITLE BELOW
title(ax, 'UAV City Model', ...
      'FontSize', 14, 'FontWeight', 'bold', 'Color', [0.2 0.2 0.5]);

xlim(ax, [-50 citySize+50]);
ylim(ax, [-50 citySize+50]);
zlim(ax, [0 300]);

% Set view angle
view(ax, [-35 25]);

% Lighting (bright daylight)
light(ax, 'Position', sunPos, 'Style', 'local', 'Color', [1 0.95 0.8]);
light(ax, 'Position', [0 0 200], 'Style', 'infinite', 'Color', [0.6 0.6 0.7]);
lighting(ax, 'gouraud');
material(ax, 'dull');

ax.XColor = [0.3 0.3 0.4];
ax.YColor = [0.3 0.3 0.4];
ax.ZColor = [0.3 0.3 0.4];

%% Animation Loop
disp('Starting city animation');
disp(['City size: ' num2str(citySize) ' x ' num2str(citySize) ' m']);
disp(['Buildings: ' num2str(size(buildings, 1))]);
disp(['Vehicles: ' num2str(numVehicles)]);
disp(['Birds: ' num2str(numBirds)]);

animationSteps = 300;
vehicleSpeed = 2;

for step = 1:animationSteps
    % Animate birds
    for i = 1:numBirds
        % Update bird position (circular motion)
        angle = step * 0.05 + i * 2*pi/numBirds;
        radius = 100;
        newX = citySize/2 + radius * cos(angle);
        newY = citySize/2 + radius * sin(angle);
        newZ = birdPositions(i, 3) + 5*sin(step*0.1 + i);
        
        [birdX, birdY, birdZ] = sphere(10);
        set(birdHandles(i), 'XData', birdX*2 + newX, ...
                            'YData', birdY*2 + newY, ...
                            'ZData', birdZ*1 + newZ);
    end
    
    drawnow;
    pause(0.03);
end

disp('Animation complete!');


function drawBuildingWithWindows(ax, x, y, width, depth, height, color)
    % Base vertices
    vertices = [
        x, y, 0;
        x+width, y, 0;
        x+width, y+depth, 0;
        x, y+depth, 0;
        x, y, height;
        x+width, y, height;
        x+width, y+depth, height;
        x, y+depth, height;
    ];
    
    % Faces
    faces = [
        1 2 6 5;  % Front
        2 3 7 6;  % Right
        3 4 8 7;  % Back
        4 1 5 8;  % Left
        5 6 7 8;  % Top
    ];
    
    % Draw building
    patch(ax, 'Vertices', vertices, 'Faces', faces, ...
          'FaceColor', color, 'EdgeColor', [0 0 0], ...
          'LineWidth', 1.2, 'FaceAlpha', 0.9);
    
    % Add windows
    windowColor = [0.7 0.9 1]; % 
    windowSize = 3;
    windowSpacing = 8;
    
    % Front face windows
    for wx = x+windowSpacing:windowSpacing:x+width-windowSpacing
        for wz = 10:windowSpacing:height-windowSpacing
            X = [wx wx+windowSize wx+windowSize wx];
            Y = [y-0.1 y-0.1 y-0.1 y-0.1];
            Z = [wz wz wz+windowSize wz+windowSize];
            patch(ax, X, Y, Z, windowColor, 'EdgeColor', 'none');
        end
    end
    
    % Side face windows
    for wy = y+windowSpacing:windowSpacing:y+depth-windowSpacing
        for wz = 10:windowSpacing:height-windowSpacing
            X = [x+width+0.1 x+width+0.1 x+width+0.1 x+width+0.1];
            Y = [wy wy+windowSize wy+windowSize wy];
            Z = [wz wz wz+windowSize wz+windowSize];
            patch(ax, X, Y, Z, windowColor, 'EdgeColor', 'none');
        end
    end
end

%% Function to Draw Vehicle
function vHandle = drawVehicle(ax, x, y, z, length, width, height, color)
    % Vehicle body (simple box)
    vertices = [
        x-length/2, y-width/2, z;
        x+length/2, y-width/2, z;
        x+length/2, y+width/2, z;
        x-length/2, y+width/2, z;
        x-length/2, y-width/2, z+height;
        x+length/2, y-width/2, z+height;
        x+length/2, y+width/2, z+height;
        x-length/2, y+width/2, z+height;
    ];
    
    faces = [
        1 2 6 5;
        2 3 7 6;
        3 4 8 7;
        4 1 5 8;
        5 6 7 8;
        1 2 3 4;
    ];
    
    vHandle = patch(ax, 'Vertices', vertices, 'Faces', faces, ...
                    'FaceColor', color, 'EdgeColor', [0 0 0], ...
                    'LineWidth', 1, 'FaceAlpha', 0.95);
    
    % Add windows (darker color)
    windowVertices = [
        x-length/4, y-width/2+0.2, z+height*0.6;
        x+length/4, y-width/2+0.2, z+height*0.6;
        x+length/4, y+width/2-0.2, z+height*0.6;
        x-length/4, y+width/2-0.2, z+height*0.6;
        x-length/4, y-width/2+0.2, z+height*0.95;
        x+length/4, y-width/2+0.2, z+height*0.95;
        x+length/4, y+width/2-0.2, z+height*0.95;
        x-length/4, y+width/2-0.2, z+height*0.95;
    ];
    
    patch(ax, 'Vertices', windowVertices, 'Faces', faces, ...
          'FaceColor', [0.2 0.3 0.4], 'EdgeColor', 'none', 'FaceAlpha', 0.7);
end
