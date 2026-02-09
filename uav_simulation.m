function uav_simulation()
    % Create the city environment
    createCityEnvironment();
    
    % Setup UAV and trajectory
    [uav, trajectory] = setupUAV();
    
    % Generate bird obstacles and get their positions
    birdPositions = generateBirds();
    
    % Check for collisions
    checkTrajectoryCollision(trajectory, birdPositions);
    
    % Add legend
    legend({'Ground', 'Roads', 'Buildings', 'Trajectory', 'Start', 'End', 'Bird Obstacles'}, ...
           'Location', 'northeastoutside');
end

function createCityEnvironment()
    % Initialize figure
    figure('Name', 'UAV City Simulation', 'NumberTitle', 'off', 'Color', 'white');
    hold on;
    grid on;
    axis equal;
    view(3);
    xlabel('X (m)');
    ylabel('Y (m)');
    zlabel('Z (m)');
    title('UAV Path Planning in City with Bird Obstacles');
    axis([0 500 0 500 0 150]);
    
    % Lighting
    camlight('headlight');
    lighting gouraud;
    
    % Create city ground with roads
    [xGround, yGround] = meshgrid(0:500, 0:500);
    zGround = zeros(size(xGround));
    surf(xGround, yGround, zGround, 'FaceColor', [0.4 0.4 0.4], 'EdgeColor', 'none');
    
    % Add roads
    roadWidth = 15;
    for x = 50:100:450
        patch([x x x+roadWidth x+roadWidth], [0 500 500 0], [0.1 0.1 0.1 0.1], 'k');
    end
    for y = 50:100:450
        patch([0 500 500 0], [y y y+roadWidth y+roadWidth], [0.1 0.1 0.1 0.1], 'k');
    end
    
    % Generate buildings
    rng(42);
    for x = 25:100:475
        for y = 25:100:475
            if rand() > 0.2
                height = 10 + rand()*90;
                color = [0.5+rand()*0.5, 0.5+rand()*0.5, 0.5+rand()*0.5];
                vertices = [x-20 y-20 0; x+20 y-20 0; x+20 y+20 0; x-20 y+20 0;
                           x-20 y-20 height; x+20 y-20 height; x+20 y+20 height; x-20 y+20 height];
                faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
                patch('Vertices', vertices, 'Faces', faces, 'FaceColor', color, 'EdgeColor', 'k');
            end
        end
    end
end

function birdPositions = generateBirds()
    % Create bird-shaped obstacles
    birdPositions = [150 150 80; 300 100 60; 200 400 70; 400 300 90; 100 300 50];
    
    % Draw each bird
    for i = 1:size(birdPositions, 1)
        drawBird(birdPositions(i,1), birdPositions(i,2), birdPositions(i,3));
    end
    
    % Add flying bird formations
    theta = linspace(0, 2*pi, 7);
    xFormation = 300 + 40*cos(theta(1:end-1));
    yFormation = 300 + 40*sin(theta(1:end-1));
    zFormation = 70 * ones(1,6);
    
    for i = 1:6
        drawBird(xFormation(i), yFormation(i), zFormation(i));
        birdPositions = [birdPositions; xFormation(i) yFormation(i) zFormation(i)];
    end
end

function drawBird(x, y, z)
    % Body (ellipsoid)
    [X,Y,Z] = ellipsoid(x, y, z, 3, 1.5, 1.5, 20);
    surf(X, Y, Z, 'FaceColor', [0.6 0.3 0.1], 'EdgeColor', 'none');
    
    % Head
    [X,Y,Z] = sphere(10);
    surf(X*1.5 + x + 3.5, Y*1.5 + y, Z*1.5 + z, 'FaceColor', [0.6 0.3 0.1], 'EdgeColor', 'none');
    
    % Beak
    [X,Y,Z] = cylinder([0.5 0], 10);
    surf(X + x + 4.5, Y + y, Z*1.5 + z, 'FaceColor', [1 0.8 0.2], 'EdgeColor', 'none');
    
    % Wings
    [X,Y,Z] = ellipsoid(x, y+2, z, 5, 0.5, 1.5, 20);
    surf(X, Y, Z, 'FaceColor', [0.5 0.25 0.1], 'EdgeColor', 'none');
    [X,Y,Z] = ellipsoid(x, y-2, z, 5, 0.5, 1.5, 20);
    surf(X, Y, Z, 'FaceColor', [0.5 0.25 0.1], 'EdgeColor', 'none');
end

function [uav, trajectory] = setupUAV()
    % UAV initial position and parameters
    uav.position = [50, 50, 30];
    uav.size = 5;
    
    % Generate trajectory
    waypoints = [50 50 30; 100 100 50; 200 150 70; 300 200 60; 400 400 40];
    t = linspace(0, 1, size(waypoints,1));
    ti = linspace(0, 1, 100);
    
    trajectory.x = interp1(t, waypoints(:,1), ti, 'pchip');
    trajectory.y = interp1(t, waypoints(:,2), ti, 'pchip');
    trajectory.z = interp1(t, waypoints(:,3), ti, 'pchip');
    
    % Draw UAV and trajectory
    drawUAV(uav);
    drawTrajectory(trajectory);
end

function drawUAV(uav)
    % Draw quadcopter
    [X,Y,Z] = sphere(10);
    surf(X*uav.size/3 + uav.position(1), ...
         Y*uav.size/3 + uav.position(2), ...
         Z*uav.size/3 + uav.position(3), ...
         'FaceColor', 'k', 'EdgeColor', 'none');
    
    % Arms
    armLength = uav.size;
    angles = 0:90:270;
    for angle = angles
        [x,y] = pol2cart(deg2rad(angle), armLength/2);  % Fixed this line
        plot3([uav.position(1), uav.position(1)+x], ...
              [uav.position(2), uav.position(2)+y], ...
              [uav.position(3), uav.position(3)], 'b', 'LineWidth', 2);
    end
end

function drawTrajectory(trajectory)
    plot3(trajectory.x, trajectory.y, trajectory.z, 'b-', 'LineWidth', 2);
    plot3(trajectory.x(1), trajectory.y(1), trajectory.z(1), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
    plot3(trajectory.x(end), trajectory.y(end), trajectory.z(end), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
end

function checkTrajectoryCollision(trajectory, birdPositions)
    collision = false;
    minDistance = 10; % Minimum safe distance from birds
    
    for i = 1:length(trajectory.x)
        point = [trajectory.x(i), trajectory.y(i), trajectory.z(i)];
        
        % Check distance to all birds
        distances = sqrt(sum((birdPositions - point).^2, 2));
        if any(distances < minDistance)
            collision = true;
            plot3(point(1), point(2), point(3), 'rx', 'MarkerSize', 10, 'LineWidth', 2);
        end
    end
    
    if collision
        warning('Trajectory has potential bird collisions!');
    else
        disp('Trajectory is clear of bird obstacles');
    end
end

