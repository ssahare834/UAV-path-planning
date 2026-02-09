function create_2d_Environment()
    % Create a figure for the environment
    figure('Name', 'UAV Path Planning Environment', 'NumberTitle', 'off');
    axis equal;
    grid on;
    hold on;
    xlabel('X Position (m)');
    ylabel('Y Position (m)');
    title('2D UAV Environment with Buildings and Roads');
    
    % Set environment boundaries (1000m x 1000m area)
    xlim([0 1000]);
    ylim([0 1000]);
    
    % Create roads (as lines)
    createRoads();
    
    % Create buildings (as rectangular obstacles)
    createBuildings();
    
    % Add start and goal positions
    plot(50, 50, 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
    text(50, 70, 'Start', 'Color', 'g', 'FontWeight', 'bold');
    
    plot(950, 950, 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
    text(950, 970, 'Goal', 'Color', 'r', 'FontWeight', 'bold');
    
    hold off;
end

function createRoads()
    % Main roads (thicker lines)
    roadWidth = 10;
    
    % Horizontal roads
    rectangle('Position', [0 400 1000 roadWidth], 'FaceColor', [0.5 0.5 0.5], 'EdgeColor', 'k');
    rectangle('Position', [0 600 1000 roadWidth], 'FaceColor', [0.5 0.5 0.5], 'EdgeColor', 'k');
    
    % Vertical roads
    rectangle('Position', [300 0 roadWidth 1000], 'FaceColor', [0.5 0.5 0.5], 'EdgeColor', 'k');
    rectangle('Position', [700 0 roadWidth 1000], 'FaceColor', [0.5 0.5 0.5], 'EdgeColor', 'k');
    
    % Secondary roads (thinner lines)
    secondaryWidth = 6;
    
    % Horizontal secondary roads
    rectangle('Position', [0 200 1000 secondaryWidth], 'FaceColor', [0.7 0.7 0.7], 'EdgeColor', 'k');
    rectangle('Position', [0 800 1000 secondaryWidth], 'FaceColor', [0.7 0.7 0.7], 'EdgeColor', 'k');
    
    % Vertical secondary roads
    rectangle('Position', [100 0 secondaryWidth 1000], 'FaceColor', [0.7 0.7 0.7], 'EdgeColor', 'k');
    rectangle('Position', [500 0 secondaryWidth 1000], 'FaceColor', [0.7 0.7 0.7], 'EdgeColor', 'k');
    rectangle('Position', [900 0 secondaryWidth 1000], 'FaceColor', [0.7 0.7 0.7], 'EdgeColor', 'k');
end

function createBuildings()
    % Building properties
    colors = [0.8 0.6 0.4; 0.6 0.4 0.2; 0.4 0.4 0.4; 0.3 0.3 0.7];
    
    % Define buildings as [x, y, width, height]
    buildings = [
        % Block 1 (top-left)
        50, 650, 80, 120;
        150, 650, 100, 150;
        50, 500, 120, 100;
        200, 550, 80, 200;
        
        % Block 2 (top-right)
        750, 650, 100, 120;
        850, 700, 100, 100;
        750, 500, 150, 80;
        900, 550, 80, 150;
        
        % Block 3 (bottom-left)
        50, 150, 100, 100;
        150, 50, 120, 120;
        50, 250, 80, 100;
        200, 200, 100, 150;
        
        % Block 4 (bottom-right)
        750, 150, 120, 100;
        850, 50, 100, 120;
        750, 250, 80, 150;
        900, 200, 80, 100;
        
        % Center buildings
        400, 400, 100, 100;
        500, 500, 120, 80;
        400, 600, 80, 120;
        600, 400, 80, 80;
        600, 600, 100, 100
    ];
    
    % Draw buildings
    for i = 1:size(buildings, 1)
        colorIdx = mod(i-1, size(colors, 1)) + 1;
        rectangle('Position', buildings(i,:), ...
                 'FaceColor', colors(colorIdx,:), ...
                 'EdgeColor', 'k', ...
                 'LineWidth', 1);
        
        % Add building height indicator (for visualization)
        height = randi([20 50]); % Random height for 3D effect
        draw3DEffect(buildings(i,1:4), height);
    end
end

function draw3DEffect(building, height)
    % Draw a simple 3D effect to represent building height
    x = building(1);
    y = building(2);
    w = building(3);
    h = building(4);
    
    % Top face
    patch([x x+w x+w x], [y+h y+h y+h y+h], [0 height height 0], ...
          [0.7 0.7 0.7], 'FaceAlpha', 0.5, 'EdgeColor', 'k');
    
    % Side face
    patch([x+w x+w x+w x+w], [y y y+h y+h], [0 height height 0], ...
          [0.6 0.6 0.6], 'FaceAlpha', 0.5, 'EdgeColor', 'k');
end