function uav_path_realistic_3d()
    % Create figure with optimized settings
    fig = figure('Color', 'white', 'Position', [100 100 1200 800], 'Name', '3D UAV Path with Realistic Buildings');
    ax = axes('Parent', fig);
    hold(ax, 'on');
    axis(ax, 'equal');
    grid(ax, 'on');
    view(ax, 3);
    xlim(ax, [0 10]);
    ylim(ax, [0 10]);
    zlim(ax, [0 10]); % Increased height limit for tall buildings
    title(ax, 'UAV Navigation with Realistic City Environment', 'FontSize', 14);
    xlabel(ax, 'X Position (km)');
    ylabel(ax, 'Y Position (km)');
    zlabel(ax, 'Altitude (km)');
    
    % Lighting setup for realistic appearance
    set(ax, 'Color', [0.8 0.9 1]); % Sky blue background
    camlight('headlight');
    light('Style', 'infinite', 'Position', [1 2 3], 'Color', [1 0.9 0.8]); % Warm sunlight
    light('Style', 'local', 'Position', [5 5 5], 'Color', [0.7 0.8 1]); % Cool fill light
    material dull;
    
    % Create realistic city environment
    buildings = create_realistic_city(ax);
    
    % Generate and plot optimal UAV path
    generate_optimal_uav_path(ax, buildings);
    
    % Final adjustments
    legend(ax, 'show', 'Location', 'northeast');
    hold(ax, 'off');
    rotate3d(ax, 'on');
    set(fig, 'WindowState', 'maximized');
end

function buildings = create_realistic_city(ax)
    % Create roads with better visualization
    road_width = 0.3;
    road_color = [0.4 0.4 0.4];
    
    % Main roads (thicker)
    for i = 0:2:10
        % Horizontal roads
        patch(ax, [0 10 10 0], [i i i i]+road_width/2*[-1 -1 1 1], [0 0 0 0], ...
              road_color, 'EdgeColor', 'none', 'FaceAlpha', 1, 'FaceLighting', 'gouraud');
        % Vertical roads
        patch(ax, [i i i i]+road_width/2*[-1 -1 1 1], [0 10 10 0], [0 0 0 0], ...
              road_color, 'EdgeColor', 'none', 'FaceAlpha', 1, 'FaceLighting', 'gouraud');
    end
    
    % Add road markings
    for i = 0:0.5:10
        % Center lines
        patch(ax, [i-0.1 i+0.1 i+0.1 i-0.1], [5-0.02 5-0.02 5+0.02 5+0.02], [0.01 0.01 0.01 0.01], ...
              [1 1 0], 'EdgeColor', 'none');
        patch(ax, [5-0.02 5-0.02 5+0.02 5+0.02], [i-0.1 i+0.1 i+0.1 i-0.1], [0.01 0.01 0.01 0.01], ...
              [1 1 0], 'EdgeColor', 'none');
    end
    
    % Create realistic buildings with varied architecture
    building_specs = {
        % x, y, width, depth, height, type, color
        {2, 3, 1.5, 1.2, 2.5, 'office', [0.6 0.6 0.7]}, % Glass office
        {4, 2, 1.2, 1.0, 3.0, 'modern', [0.3 0.5 0.7]}, % Modern high-rise
        {6, 4, 1.8, 1.5, 2.0, 'apartment', [0.7 0.6 0.5]}, % Apartment
        {3, 6, 1.0, 1.5, 3.5, 'skyscraper', [0.4 0.4 0.5]}, % Skyscraper
        {7, 7, 1.5, 1.2, 4.0, 'commercial', [0.8 0.7 0.6]}, % Commercial
        {5, 5, 2.0, 2.0, 1.8, 'historic', [0.5 0.4 0.3]}, % Historic
        {8, 2, 1.2, 1.0, 2.2, 'office', [0.9 0.9 0.95]}, % Glass office
        {2, 8, 1.5, 1.0, 3.0, 'modern', [0.2 0.3 0.4]}  % Modern
    };
    
    buildings = cell(length(building_specs), 1);
    
    for i = 1:length(building_specs)
        spec = building_specs{i};
        x = spec{1}; y = spec{2}; w = spec{3}; d = spec{4}; h = spec{5}; 
        type = spec{6}; color = spec{7};
        
        buildings{i} = [x, y, w, d, h];
        
        % Create building with realistic features based on type
        switch type
            case 'office'
                create_office_building(ax, x, y, w, d, h, color);
            case 'modern'
                create_modern_building(ax, x, y, w, d, h, color);
            case 'skyscraper'
                create_skyscraper(ax, x, y, w, d, h, color);
            otherwise
                create_generic_building(ax, x, y, w, d, h, color);
        end
    end
    
    % Add ground plane with texture
    [X,Y] = meshgrid(0:0.5:10, 0:0.5:10);
    Z = zeros(size(X));
    surf(ax, X, Y, Z, 'FaceColor', [0.7 0.7 0.7], 'EdgeColor', 'none', 'FaceAlpha', 1);
end

function create_office_building(ax, x, y, w, d, h, color)
    % Base shape
    vertices = [x-w/2 y-d/2 0; x+w/2 y-d/2 0; x+w/2 y+d/2 0; x-w/2 y+d/2 0;
               x-w/2 y-d/2 h; x+w/2 y-d/2 h; x+w/2 y+d/2 h; x-w/2 y+d/2 h];
    faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    
    % Main structure
    patch(ax, 'Vertices', vertices, 'Faces', faces, ...
         'FaceColor', color, 'EdgeColor', 'none', ...
         'FaceAlpha', 0.8, 'FaceLighting', 'gouraud', 'SpecularStrength', 0.3);
    
    % Add window details
    window_color = [0.7 0.8 1];
    for z = 0.2:0.2:h-0.2
        for x_pos = x-w/2+0.1:0.2:x+w/2-0.1
            for y_pos = y-d/2+0.1:0.2:y+d/2-0.1
                if rand() > 0.4 % Random window placement
                    patch(ax, [x_pos x_pos+0.15 x_pos+0.15 x_pos], ...
                              [y_pos y_pos y_pos+0.15 y_pos+0.15], ...
                              [z z z z]+0.01, window_color, ...
                              'EdgeColor', 'none', 'FaceAlpha', 0.7, 'FaceLighting', 'gouraud');
                end
            end
        end
    end
    
    % Add rooftop details
    patch(ax, [x-w/2+0.1 x+w/2-0.1 x+w/2-0.1 x-w/2+0.1], ...
              [y-d/2+0.1 y-d/2+0.1 y+d/2-0.1 y+d/2-0.1], ...
              [h h h h]+0.1, [0.3 0.3 0.3], 'EdgeColor', 'none');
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
    
    % Generate path with RRT* algorithm (simplified)
    path = rrt_star_path_planner(start, goal, buildings);
    
    % Plot original straight path
    plot3(ax, [start(1) goal(1)], [start(2) goal(2)], [start(3) goal(3)], ...
          '--', 'Color', [0 0.4 1], 'LineWidth', 1.5, 'DisplayName', 'Direct Path');
    
    % Plot optimized path
    plot3(ax, path(:,1), path(:,2), path(:,3), '-', ...
          'Color', [0 0.8 0.2], 'LineWidth', 2.5, 'DisplayName', 'Optimized Path');
    
    % Add path markers
    for i = 1:3:size(path,1)-1
        dir = path(i+1,:) - path(i,:);
        quiver3(ax, path(i,1), path(i,2), path(i,3), ...
               dir(1)*0.8, dir(2)*0.8, dir(3)*0.8, ...
               'Color', [0 0.6 0], 'LineWidth', 1.5, 'MaxHeadSize', 0.5);
    end
end

function path = rrt_star_path_planner(start, goal, buildings)
    % Simplified RRT* path planner
    max_nodes = 500;
    goal_threshold = 0.5;
    step_size = 0.5;
    
    % Initialize tree
    tree.vertices = start;
    tree.edges = [];
    tree.costs = 0;
    
    for i = 1:max_nodes
        % Sample random point (90% bias toward goal)
        if rand() < 0.9
            sample = goal + randn(1,3)*0.2;
            sample(3) = max(0.5, min(5, sample(3))); % Keep within altitude bounds
        else
            sample = [rand()*10, rand()*10, 0.5+rand()*4.5];
        end
        
        % Find nearest node
        [nearest_idx, nearest_dist] = find_nearest(tree.vertices, sample);
        nearest_node = tree.vertices(nearest_idx,:);
        
        % Steer toward sample
        direction = (sample - nearest_node)/norm(sample - nearest_node);
        new_point = nearest_node + direction*min(step_size, nearest_dist);
        
        % Check for collisions
        if ~check_path_collision(nearest_node, new_point, buildings)
            % Find nearby vertices for potential rewiring
            nearby_idxs = find(sqrt(sum((tree.vertices - new_point).^2, 2)) < 1.5);
            
            % Add to tree
            new_idx = size(tree.vertices,1) + 1;
            tree.vertices = [tree.vertices; new_point];
            
            % Connect to best parent
            min_cost = inf;
            best_parent = nearest_idx;
            for j = 1:length(nearby_idxs)
                cost = tree.costs(nearby_idxs(j)) + norm(new_point - tree.vertices(nearby_idxs(j),:));
                if cost < min_cost && ~check_path_collision(tree.vertices(nearby_idxs(j),:), new_point, buildings)
                    min_cost = cost;
                    best_parent = nearby_idxs(j);
                end
            end
            
            tree.edges = [tree.edges; best_parent new_idx];
            tree.costs = [tree.costs; tree.costs(best_parent) + norm(new_point - tree.vertices(best_parent,:))];
            
            % Rewire tree
            for j = 1:length(nearby_idxs)
                if nearby_idxs(j) ~= best_parent
                    alt_cost = tree.costs(new_idx) + norm(tree.vertices(nearby_idxs(j),:) - new_point);
                    if alt_cost < tree.costs(nearby_idxs(j))
                        if ~check_path_collision(new_point, tree.vertices(nearby_idxs(j),:), buildings)
                            % Update parent
                            tree.edges(tree.edges(:,2) == nearby_idxs(j),:) = [new_idx nearby_idxs(j)];
                            tree.costs(nearby_idxs(j)) = alt_cost;
                        end
                    end
                end
            end
            
            % Check if goal is reached
            if norm(new_point - goal) < goal_threshold
                break;
            end
        end
    end
    
    % Extract path
    path = goal;
    current_idx = size(tree.vertices,1);
    
    while current_idx > 1
        parent = tree.edges(tree.edges(:,2) == current_idx, 1);
        path = [tree.vertices(parent,:); path];
        current_idx = parent;
    end
    
    path = [start; path];
    
    % Simplify path
    simple_path = path(1,:);
    i = 1;
    
    while i < size(path,1)
        for j = size(path,1):-1:i+1
            if ~check_path_collision(path(i,:), path(j,:), buildings)
                simple_path = [simple_path; path(j,:)];
                i = j;
                break;
            end
        end
        i = i + 1;
    end
    
    % Add smooth altitude transitions
    for i = 2:size(simple_path,1)-1
        if simple_path(i-1,3) ~= simple_path(i+1,3)
            simple_path(i,3) = (simple_path(i-1,3) + simple_path(i+1,3))/2;
        end
    end
    
    path = simple_path;
end

function collision = check_path_collision(p1, p2, buildings)
    % Check if path segment collides with any buildings
    collision = false;
    for i = 1:length(buildings)
        b = buildings{i};
        box_min = [b(1)-b(3)/2, b(2)-b(4)/2, 0];
        box_max = [b(1)+b(3)/2, b(2)+b(4)/2, b(5)];
        
        % Fast AABB collision check
        if line_intersects_aabb(p1, p2, box_min, box_max)
            collision = true;
            return;
        end
    end
end

function intersect = line_intersects_aabb(p1, p2, box_min, box_max)
    % Line to AABB intersection using slab method
    dir = 0.5 * (p2 - p1);
    mid = p1 + dir;
    dir = abs(dir);
    
    % Translate box to origin
    t_min = (box_min - mid) ./ dir;
    t_max = (box_max - mid) ./ dir;
    
    t_near = max(max(min(t_min(1), t_max(1)), min(t_min(2), t_max(2))), min(t_min(3), t_max(3)));
    t_far = min(min(max(t_min(1), t_max(1)), max(t_min(2), t_max(2))), max(t_min(3), t_max(3)));
    
    intersect = (t_near <= t_far) && (t_far >= 0);
end