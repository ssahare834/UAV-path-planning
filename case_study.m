function case_study()
    % Create figure with optimized settings
    fig = figure('Color', 'white', 'Position', [100 100 1200 800]);
    ax = axes('Parent', fig);
    hold(ax, 'on');
    axis(ax, 'equal');
    grid(ax, 'on');
    view(ax, 3);
    xlim(ax, [0 10]);
    ylim(ax, [0 10]);
    zlim(ax, [0 6]);
    title(ax, '3D UAV Path Planning with Obstacle Avoidance', 'FontSize', 14);
    xlabel(ax, 'X Position (km)', 'FontSize', 12);
    ylabel(ax, 'Y Position (km)', 'FontSize', 12);
    zlabel(ax, 'Altitude (km)', 'FontSize', 12);
    
    % Create bright environment with sunlight
    set(ax, 'Color', [0.8 0.9 1]); % Sky blue background
    light('Style', 'infinite', 'Position', [1 2 3], 'Color', [1 1 0.9]); % Sunlight
    light('Style', 'local', 'Position', [5 5 10], 'Color', [0.8 0.8 1]); % Ambient
    
    % Create optimized 3D city environment
    buildings = create_optimized_3d_city(ax);
    
    % Generate and plot optimal UAV path with smart avoidance
    generate_optimal_uav_path(ax, buildings);
    
    % Final adjustments
    legend(ax, 'Location', 'northeast', 'FontSize', 10);
    hold(ax, 'off');
    rotate3d(ax, 'on');
end

function buildings = create_optimized_3d_city(ax)
    % Create roads with better visualization
    road_width = 0.3;
    road_color = [0.7 0.7 0.7];
    
    % Main roads (thicker)
    for i = 0:2:10
        % Horizontal roads
        patch(ax, [0 10 10 0], [i i i i]+road_width/2*[-1 -1 1 1], [0 0 0 0], ...
              road_color, 'EdgeColor', 'none', 'FaceAlpha', 0.9, 'FaceLighting', 'gouraud');
        % Vertical roads
        patch(ax, [i i i i]+road_width/2*[-1 -1 1 1], [0 10 10 0], [0 0 0 0], ...
              road_color, 'EdgeColor', 'none', 'FaceAlpha', 0.9, 'FaceLighting', 'gouraud');
    end
    
    % Create optimized 3D buildings with varied appearances
    rng(42);
    building_colors = [0.3 0.3 0.8; 0.2 0.5 0.7; 0.4 0.4 0.6; 0.1 0.3 0.9];
    buildings = cell(1, 20); % More buildings for better demo
    
    for i = 1:20
        valid = false;
        while ~valid
            x = 0.5 + rand()*9;
            y = 0.5 + rand()*9;
            w = 0.4 + rand()*1.6;
            d = 0.4 + rand()*1.6;
            h = 1 + rand()*4; % Taller buildings in vicinity ò the environment
            % enter the value ò the simulation in the model of the system
            % in ht e ne df rht e
            
            % Better placement logic
            road_dist = min(abs(x-round(x)), abs(y-round(y)));
            if road_dist > (max(w,d)/2 + 0.3)
                valid = true;
            end
        end
        
        buildings{i} = [x, y, w, d, h];
        color = building_colors(randi(size(building_colors,1)),:);
        
        % Create building with windows
        create_building(ax, x, y, w, d, h, color);
    end
    
    % Add ground plane
    patch(ax, [0 10 10 0], [0 0 10 10], [0 0 0 0], ...
          [0.9 0.95 0.9], 'EdgeColor', 'none', 'FaceAlpha', 1, 'FaceLighting', 'gouraud');
end

function create_building(ax, x, y, w, d, h, color)
    % Base cuboid
    vertices = [x-w/2 y-d/2 0; x+w/2 y-d/2 0; x+w/2 y+d/2 0; x-w/2 y+d/2 0;
               x-w/2 y-d/2 h; x+w/2 y-d/2 h; x+w/2 y+d/2 h; x-w/2 y+d/2 h];
    faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    
    patch(ax, 'Vertices', vertices, 'Faces', faces, ...
         'FaceColor', color, 'EdgeColor', 'none', ...
         'FaceAlpha', 0.8, 'FaceLighting', 'gouraud');
    
    % Add windows (texture effect)
    window_color = [0.8 0.9 1];
    for z = 0.5:0.5:h-0.5
        for x_pos = x-w/2+0.1:0.3:x+w/2-0.1
            for y_pos = y-d/2+0.1:0.3:y+d/2-0.1
                if rand() > 0.3 % Random window placement
                    patch(ax, [x_pos x_pos+0.1 x_pos+0.1 x_pos], ...
                              [y_pos y_pos y_pos+0.1 y_pos+0.1], ...
                              [z z z z]+0.01, window_color, ...
                              'EdgeColor', 'none', 'FaceAlpha', 0.7);
                end
            end
        end
    end
end

function generate_optimal_uav_path(ax, buildings)
    % Start and goal points
    start = [1, 1, 0.5];
    goal = [9, 9, 0.5];
    
    % Plot points with better visibility
    plot3(ax, start(1), start(2), start(3), 'o', ...
          'MarkerSize', 12, 'MarkerFaceColor', [0 0.8 0], ...
          'MarkerEdgeColor', 'k', 'LineWidth', 1.5, 'DisplayName', 'Start');
    plot3(ax, goal(1), goal(2), goal(3), 'o', ...
          'MarkerSize', 12, 'MarkerFaceColor', [0.8 0 0], ...
          'MarkerEdgeColor', 'k', 'LineWidth', 1.5, 'DisplayName', 'Goal');
    
    % Generate path with smart obstacle avoidance
    path = plan_optimal_path(start, goal, buildings);
    
    % Plot original straight path
    plot3(ax, [start(1) goal(1)], [start(2) goal(2)], [start(3) goal(3)], ...
          '--', 'Color', [0 0.4 1], 'LineWidth', 1.5, 'DisplayName', 'Direct Path');
    
    % Plot optimized path
    plot3(ax, path(:,1), path(:,2), path(:,3), '-', ...
          'Color', [0 0.8 0.2], 'LineWidth', 2.5, 'DisplayName', 'Optimized Path');
    
    % Add path markers
    for i = 1:size(path,1)-1
        % Calculate direction vector
        dir = path(i+1,:) - path(i,:);
        dir = dir/norm(dir)*0.3;
        
        % Draw arrow
        arrow_start = path(i,:) + dir*0.3;
        quiver3(ax, arrow_start(1), arrow_start(2), arrow_start(3), ...
               dir(1), dir(2), dir(3), ...
               'Color', [0 0.6 0], 'LineWidth', 1.5, ...
               'MaxHeadSize', 0.5, 'AutoScale', 'off');
    end
end

function path = plan_optimal_path(start, goal, buildings)
    % Simple path planner with obstacle avoidance
    path = start;
    current_pos = start;
    max_altitude = 5;
    step_size = 0.5;
    max_iterations = 100;
    
    for iter = 1:max_iterations
        % Check if we've reached the goal
        if norm(current_pos - goal) < step_size
            path = [path; goal];
            break;
        end
        
        % Calculate direction to goal
        direction = (goal - current_pos);
        direction = direction/norm(direction);
        
        % Check for obstacles in current direction
        [collision, building] = check_collision(current_pos, direction, buildings);
        
        if collision
            % Obstacle avoidance strategy
            avoidance_point = calculate_avoidance(current_pos, building, goal, max_altitude);
            path = [path; avoidance_point];
            current_pos = avoidance_point;
        else
            % Move toward goal
            next_pos = current_pos + direction*step_size;
            path = [path; next_pos];
            current_pos = next_pos;
        end
    end
    
    % Simplify path (remove unnecessary points)
    path = simplify_path(path, buildings);
end

function [collision, building] = check_collision(pos, dir, buildings)
    % Check for collisions with buildings
    collision = false;
    building = [];
    look_ahead = 1.0; % How far to check for collisions
    
    for i = 1:length(buildings)
        b = buildings{i};
        building_box = [b(1)-b(3)/2, b(2)-b(4)/2, 0, b(3), b(4), b(5)];
        
        % Check line segment from pos to pos+dir*look_ahead
        if line_intersects_cuboid(pos, pos + dir*look_ahead, building_box)
            collision = true;
            building = b;
            return;
        end
    end
end

function avoidance_point = calculate_avoidance(pos, building, goal, max_alt)
    % Smart avoidance strategy - chooses best option (around or over)
    bx = building(1); by = building(2); bw = building(3); bd = building(4); bh = building(5);
    
    % Option 1: Fly over the building
    over_height = bh + 0.5; % 0.5km above building
    if over_height <= max_alt
        over_point = [bx, by, over_height];
        over_cost = norm(over_point - pos) + norm(goal - over_point);
    else
        over_cost = Inf;
    end
    
    % Option 2: Go around the building (choose shortest side)
    % Left/right options
    left_point = [bx - bw/2 - 0.5, by, pos(3)];
    right_point = [bx + bw/2 + 0.5, by, pos(3)];
    
    % Front/back options
    front_point = [bx, by - bd/2 - 0.5, pos(3)];
    back_point = [bx, by + bd/2 + 0.5, pos(3)];
    
    % Calculate costs for each option
    options = [left_point; right_point; front_point; back_point];
    costs = arrayfun(@(i) norm(options(i,:) - pos) + norm(goal - options(i,:)), 1:size(options,1));
    
    % Find minimum cost option
    [min_cost, idx] = min([over_cost, costs]);
    
    if idx == 1 % Over is best
        avoidance_point = over_point;
    else % Around is best
        avoidance_point = options(idx-1,:);
    end
    
    % Add intermediate point for smoother path
    if idx == 1 % For over path
        avoidance_point = [mean([pos(1:2); bx, by]), (pos(3)+over_height)/2;
                    over_point;
                    mean([over_point(1:2); goal(1:2)]), (over_height+goal(3))/2];
    end
end

function simple_path = simplify_path(path, buildings)
    % Remove unnecessary points while maintaining obstacle avoidance
    simple_path = path(1,:);
    i = 1;
    
    while i < size(path,1)
        for j = size(path,1):-1:i+1
            if ~path_has_collision(path(i,:), path(j,:), buildings)
                simple_path = [simple_path; path(j,:)];
                i = j;
                break;
            end
        end
        i = i + 1;
    end
end

function collision = path_has_collision(p1, p2, buildings)
    % Check if path segment collides with any buildings
    collision = false;
    for i = 1:length(buildings)
        b = buildings{i};
        building_box = [b(1)-b(3)/2, b(2)-b(4)/2, 0, b(3), b(4), b(5)];
        if line_intersects_cuboid(p1, p2, building_box)
            collision = true;
            return;
        end
    end
end

function intersects = line_intersects_cuboid(p1, p2, cuboid)
    % Optimized 3D line-cuboid intersection check
    % Using separating axis theorem
    
    % Cuboid parameters
    c_min = cuboid(1:3);
    c_max = cuboid(1:3) + cuboid(4:6);
    
    % Line direction
    dir = p2 - p1;
    
    % Line midpoint and half-length
    mid = (p1 + p2)/2;
    half_len = norm(dir)/2;
    dir = dir/(half_len*2);
    
    % Cuboid midpoint and half-extents
    c_mid = (c_min + c_max)/2;
    c_ext = (c_max - c_min)/2;
    
    % Translate to origin
    mid = mid - c_mid;
    
    % Check along each axis
    for i = 1:3
        if abs(mid(i)) > c_ext(i) + half_len*abs(dir(i))
            intersects = false;
            return;
        end
    end
    
    % Check cross products
    if abs(mid(2)*dir(3) - mid(3)*dir(2)) > c_ext(2)*abs(dir(3)) + c_ext(3)*abs(dir(2)) + eps
        intersects = false;
        return;
    end
    if abs(mid(1)*dir(3) - mid(3)*dir(1)) > c_ext(1)*abs(dir(3)) + c_ext(3)*abs(dir(1)) + eps
        intersects = false;
        return;
    end
    if abs(mid(1)*dir(2) - mid(2)*dir(1)) > c_ext(1)*abs(dir(2)) + c_ext(2)*abs(dir(1)) + eps
        intersects = false;
        return;
    end
    
    intersects = true;
end