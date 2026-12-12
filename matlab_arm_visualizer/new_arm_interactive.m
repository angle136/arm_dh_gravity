function new_arm_interactive(mode)
%NEW_ARM_INTERACTIVE Track arm J-Link angles or manually inspect its URDF.
%   Default: read board_link frames from RTT Channel 1 and animate the URDF.
%   Press Ctrl+Alt+Shift+Z to enter/leave the protected calibration mode.
%   In calibration mode the stream is still read, but it no longer overwrites
%   the model pose; the user may adjust joint angles, directions and zero.
%   Pass 'Offline' only for a manual URDF inspection without J-Link.
%   Pass 'IMU' for the seven-axis IMU IK contract: use the fixed firmware
%   zero/directions, ignore saved real-arm calibration and disable editing.
%
%   Calibration convention:
%       q_urdf     = q_relative + q_zero
%       q_relative = q_urdf - q_zero
%   q_zero is the URDF configuration measured while the real robot is in
%   its mechanical calibration-zero pose.

    if nargin < 1 || isempty(mode)
        mode = 'JLink';
    end
    mode = validatestring(char(string(mode)), {'JLink', 'Offline', 'IMU'});
    offlineMode = strcmpi(mode, 'Offline');
    imuMode = strcmpi(mode, 'IMU');

    modelDir = fileparts(mfilename('fullpath'));
    urdfPath = fullfile(modelDir, 'robot.urdf');
    if ~isfile(urdfPath)
        error('robot.urdf was not found: %s', urdfPath);
    end

    oldDir = pwd;
    cleanup = onCleanup(@() cd(oldDir));
    cd(modelDir);

    % Keep protocol parsing beside this visualizer so the repository is portable.
    parserPath = fullfile(modelDir, 'parse_board_link_bytes.m');
    if ~isfile(parserPath)
        error('The board_link parser was not found: %s', parserPath);
    end

    sourceRobot = importrobot(urdfPath, 'DataFormat', 'row');
    % Keep all seven original joint definitions, including the base visual.
    % A fixed display mount maps CAD -Z to viewer +Z and preserves +X.
    robot = applyDisplayFrame(sourceRobot);
    robot.Gravity = [0 0 -9.81];

    [jointNames, limits] = movableJointInfo(robot);
    jointCount = numel(jointNames);
    if jointCount == 0
        error('No revolute or prismatic joints were found in robot.urdf.');
    end

    q = reshape(homeConfiguration(robot), 1, []);
    if numel(q) ~= jointCount
        q = zeros(1, jointCount);
    end
    q = clampVector(q, limits(:, 1).', limits(:, 2).');

    calibrationPath = fullfile(modelDir, 'new_arm_calibration.mat');
    calibrationVersion = 4;
    qRawZero = zeros(1, jointCount);
    % MATLAB display-only direction calibration: reverse J1, J4, J5 and J7.
    directionSigns = [ -1 1 1 -1 -1 1 -1 ];
    qZero = [-0.55690, 1.65077, 0.08600, -0.31717, ...
             -0.15131, -0.10472, -0.56549];
    if jointCount ~= numel(qZero)
        error('The default calibration reference expects seven movable joints.');
    end
    calibrationLoaded = false;
    if ~imuMode && isfile(calibrationPath)
        % Load the whole small calibration file so an older file without the
        % version field can be upgraded instead of aborting startup.
        saved = load(calibrationPath);
        if isfield(saved, 'qZero') && isnumeric(saved.qZero) && ...
                isreal(saved.qZero) && numel(saved.qZero) == jointCount && ...
                all(isfinite(saved.qZero(:)))
            if ~isfield(saved, 'jointNames') || isequal(saved.jointNames, jointNames)
                qZero = reshape(saved.qZero, 1, []);
                calibrationLoaded = true;
                if isfield(saved, 'qRawZero') && isnumeric(saved.qRawZero) && ...
                        isreal(saved.qRawZero) && numel(saved.qRawZero) == jointCount && ...
                        all(isfinite(saved.qRawZero(:)))
                    qRawZero = reshape(saved.qRawZero, 1, []);
                end
                if isfield(saved, 'calibrationVersion') && ...
                        isnumeric(saved.calibrationVersion) && isscalar(saved.calibrationVersion) && ...
                        saved.calibrationVersion >= calibrationVersion && ...
                        isfield(saved, 'directionSigns') && isnumeric(saved.directionSigns) && ...
                        isreal(saved.directionSigns) && numel(saved.directionSigns) == jointCount && ...
                        all(isfinite(saved.directionSigns(:))) && ...
                        all(abs(abs(saved.directionSigns(:)) - 1) < 1e-12)
                    directionSigns = reshape(saved.directionSigns, 1, []);
                end
            end
        end
    end
    qZero = clampVector(qZero, limits(:, 1).', limits(:, 2).');
    if ~imuMode && ~calibrationLoaded
        % Replace the previous all-zero placeholder with the requested real
        % robot calibration pose and version it so future saves are explicit.
        save(calibrationPath, 'qZero', 'qRawZero', 'directionSigns', ...
            'jointNames', 'limits', 'calibrationVersion');
    end
    % Await the first valid RTT frame before applying the live joint deltas.
    % This avoids interpreting an uninitialized raw sample as real movement.
    q = qZero;

    byteSource = [];
    telemetryTimer = [];
    parseBuffer = zeros(1, 0, 'uint8');
    latestRaw = zeros(1, jointCount);
    latestRawValid = false;
    lastRawFrameClock = [];
    latestSequence = uint8(0);
    latestStatus = uint32(0);
    acceptedFrameCount = 0;
    calibrationMode = offlineMode;
    lastStatusText = '';
    collisionCheckClock = [];
    collisionCheckAvailable = false;
    collisionDetected = false;
    collisionCheckMessage = '尚未检查';

    % Estimate the visual motion envelope once within the actual joint limits.
    % This fixed display box is not a collision-free TCP reachable volume.
    [workspaceBounds, workspaceRadius] = estimateWorkspaceBounds(robot, limits);

    fig = figure('Name', 'New Arm J-Link Live Viewer', 'NumberTitle', 'off', ...
        'Color', [0.94 0.94 0.94], 'MenuBar', 'none', 'ToolBar', 'figure', ...
        'Position', [80 80 1360 780], 'CloseRequestFcn', @closeFigure);
    ax = axes('Parent', fig, 'Position', [0.38 0.08 0.60 0.84]);
    hold(ax, 'on');

    textColor = [0.08 0.08 0.08];
    uicontrol(fig, 'Style', 'text', 'String', 'New arm | J-Link live tracking', ...
        'Units', 'normalized', 'Position', [0.02 0.95 0.35 0.035], ...
        'FontSize', 12, 'FontWeight', 'bold', 'ForegroundColor', textColor, 'BackgroundColor', get(fig, 'Color'));
    uicontrol(fig, 'Style', 'text', ...
        'String', 'RTT Channel 1: J1-J7 (rad); TOOL/status ignored. Ctrl+Alt+Shift+Z: calibration mode.', ...
        'Units', 'normalized', 'Position', [0.02 0.915 0.35 0.03], ...
        'HorizontalAlignment', 'left', 'ForegroundColor', textColor, 'BackgroundColor', get(fig, 'Color'));

    statusText = uicontrol(fig, 'Style', 'text', 'String', 'Starting J-Link RTT...', ...
        'Units', 'normalized', 'Position', [0.02 0.88 0.22 0.025], ...
        'HorizontalAlignment', 'left', 'ForegroundColor', [0.08 0.35 0.12], ...
        'BackgroundColor', get(fig, 'Color'));
    uicontrol(fig, 'Style', 'pushbutton', 'String', 'Reconnect J-Link', ...
        'Units', 'normalized', 'Position', [0.245 0.875 0.13 0.035], ...
        'Callback', @connectJLink);
    collisionIndicator = uicontrol(fig, 'Style', 'text', ...
        'String', '碰撞检查中...', 'Units', 'normalized', ...
        'Position', [0.735 0.92 0.245 0.07], 'FontSize', 15, ...
        'FontWeight', 'bold', 'ForegroundColor', [1 1 1], ...
        'BackgroundColor', [0.45 0.45 0.45], 'HorizontalAlignment', 'center', ...
        'TooltipString', '只检查 URDF 碰撞网格的机械臂自碰撞；不拦截或修改收到的关节数据。');

    controls = struct('slider', {}, 'edit', {}, 'urdf', {}, 'relative', {}, 'direction', {});
    rowHeight = min(0.083, 0.80 / jointCount);
    rowTop = 0.845;
    for index = 1:jointCount
        y = rowTop - (index - 1) * rowHeight;
        uicontrol(fig, 'Style', 'text', 'String', jointNames{index}, ...
            'Units', 'normalized', 'Position', [0.02 y 0.11 0.035], ...
            'HorizontalAlignment', 'left', 'ForegroundColor', textColor, 'BackgroundColor', get(fig, 'Color'));
        controls(index).slider = uicontrol(fig, 'Style', 'slider', ...
            'Min', limits(index, 1), 'Max', limits(index, 2), 'Value', q(index), ...
            'Units', 'normalized', 'Position', [0.13 y+0.006 0.16 0.025], ...
            'Callback', @(source, ~) sliderChanged(index, source));
        controls(index).edit = uicontrol(fig, 'Style', 'edit', ...
            'String', sprintf('%.5f', q(index)), 'Units', 'normalized', ...
            'Position', [0.30 y 0.075 0.035], ...
            'Callback', @(source, ~) editChanged(index, source));
        controls(index).urdf = uicontrol(fig, 'Style', 'text', 'String', '', ...
            'Units', 'normalized', 'Position', [0.02 y-0.032 0.12 0.025], ...
            'HorizontalAlignment', 'left', 'ForegroundColor', textColor, 'BackgroundColor', get(fig, 'Color'));
        controls(index).relative = uicontrol(fig, 'Style', 'text', 'String', '', ...
            'Units', 'normalized', 'Position', [0.13 y-0.032 0.15 0.025], ...
            'HorizontalAlignment', 'left', 'ForegroundColor', textColor, 'BackgroundColor', get(fig, 'Color'));
        controls(index).direction = uicontrol(fig, 'Style', 'checkbox', ...
            'String', 'Invert', 'Value', directionSigns(index) < 0, ...
            'Units', 'normalized', 'Position', [0.29 y 0.085 0.035], ...
            'Callback', @(source, ~) directionChanged(index, source));
    end

    uicontrol(fig, 'Style', 'text', 'String', 'URDF rad / deg', 'Units', 'normalized', ...
        'Position', [0.02 0.045 0.12 0.025], 'HorizontalAlignment', 'left', ...
        'ForegroundColor', textColor, 'BackgroundColor', get(fig, 'Color'), 'FontWeight', 'bold');
    uicontrol(fig, 'Style', 'text', 'String', 'Relative to zero', 'Units', 'normalized', ...
        'Position', [0.13 0.045 0.15 0.025], 'HorizontalAlignment', 'left', ...
        'ForegroundColor', textColor, 'BackgroundColor', get(fig, 'Color'), 'FontWeight', 'bold');
    uicontrol(fig, 'Style', 'text', 'String', 'Invert axis', 'Units', 'normalized', ...
        'Position', [0.29 0.045 0.09 0.025], 'HorizontalAlignment', 'left', ...
        'ForegroundColor', textColor, 'BackgroundColor', get(fig, 'Color'), 'FontWeight', 'bold');

    captureButton = uicontrol(fig, 'Style', 'pushbutton', 'String', 'Capture current as Q=0', ...
        'Units', 'normalized', 'Position', [0.02 0.005 0.17 0.035], 'Callback', @captureZero);
    saveButton = uicontrol(fig, 'Style', 'pushbutton', 'String', 'Save calibration', ...
        'Units', 'normalized', 'Position', [0.20 0.005 0.13 0.035], 'Callback', @saveZero);
    modeText = uicontrol(fig, 'Style', 'text', 'String', '', ...
        'Units', 'normalized', 'Position', [0.02 0.855 0.35 0.02], ...
        'HorizontalAlignment', 'left', 'ForegroundColor', textColor, ...
        'BackgroundColor', get(fig, 'Color'));
    set([captureButton saveButton], 'Enable', 'off');
    uicontrol(fig, 'Style', 'pushbutton', 'String', 'Reset view', ...
        'Units', 'normalized', 'Position', [0.39 0.03 0.10 0.04], 'Callback', @resetView);

    % One complete draw creates all STL patches. Match the old visualizer:
    % FastUpdate is reserved for later pose changes, not called at startup.
    show(robot, q, 'Parent', ax, 'PreservePlot', false, 'FastUpdate', false, ...
        'Frames', 'off', 'Visuals', 'on', 'Collisions', 'off');
    styleModelGraphics(ax);
    installFixedLighting(ax);
    configureAxes(ax, workspaceBounds);
    updateCollisionIndicator(true);
    setappdata(fig, 'ArmForceRefresh', @updateView);
    enableNewArmCameraControls(fig, ax, workspaceRadius, @toggleCalibrationMode);
    drawnow;
    updateControls();
    updateModeControls();
    if ~offlineMode
        connectJLink();
    else
        statusText.String = 'Offline mode | Ctrl+Alt+Shift+Z toggles calibration controls.';
    end

    function sliderChanged(index, source)
        q(index) = source.Value;
        updateView();
    end

    function editChanged(index, source)
        value = str2double(source.String);
        if ~isreal(value) || ~isfinite(value)
            source.String = sprintf('%.5f', q(index));
            return;
        end
        q(index) = clamp(value, limits(index, 1), limits(index, 2));
        updateView();
    end

    function captureZero(~, ~)
        if imuMode, return; end
        if ~offlineMode && ~latestRawValid
            statusText.String = 'No valid J-Link frame yet; cannot capture Q=0.';
            statusText.ForegroundColor = [0.75 0.10 0.10];
            return;
        end
        qZero = q;
        if latestRawValid
            qRawZero = latestRaw;
        else
            qRawZero = zeros(1, jointCount);
        end
        updateControls();
        statusText.ForegroundColor = [0.08 0.35 0.12];
        statusText.String = 'Captured current pose as Q=0; save calibration to keep it.';
    end

    function saveZero(~, ~)
        if imuMode, return; end
        try
            save(calibrationPath, 'qZero', 'qRawZero', 'directionSigns', ...
                'jointNames', 'limits', 'calibrationVersion');
            saved = load(calibrationPath, 'qZero', 'qRawZero', ...
                'directionSigns', 'jointNames', 'calibrationVersion');
            if ~isequal(saved.jointNames, jointNames) || ...
                    numel(saved.qZero) ~= jointCount || ...
                    any(abs(saved.qZero(:).' - qZero) > 1e-12) || ...
                    any(abs(saved.qRawZero(:).' - qRawZero) > 1e-12) || ...
                    any(abs(saved.directionSigns(:).' - directionSigns) > 1e-12)
                error('Saved calibration did not match the current zero values.');
            end
        catch saveError
            statusText.ForegroundColor = [0.75 0.10 0.10];
            statusText.String = ['Save failed: ' saveError.message];
            errordlg(sprintf('Could not save calibration:\n%s\n\n%s', ...
                calibrationPath, saveError.message), 'Calibration save failed', 'modal');
            return;
        end
        statusText.ForegroundColor = [0.08 0.35 0.12];
        statusText.String = ['Saved Q=0, raw baseline and direction signs: ' calibrationPath];
    end

    function resetView(~, ~)
        resetCamera = getappdata(fig, 'ArmResetCamera');
        resetCamera();
    end

    function updateView()
        % 仅为显示计算姿态；实时关节值不能被 MATLAB 限幅或改写。
        if any(~isfinite(q))
            updateControls();
            updateCollisionIndicator(true);
            drawnow limitrate nocallbacks;
            return;
        end
        % Preserve the user's current camera while FastUpdate changes only the
        % rigid-body transforms. No axis/grid/style recreation in callbacks.
        savedCameraPosition = ax.CameraPosition;
        savedCameraTarget = ax.CameraTarget;
        savedCameraUpVector = ax.CameraUpVector;
        savedCameraViewAngle = ax.CameraViewAngle;
        savedXLim = ax.XLim;
        savedYLim = ax.YLim;
        savedZLim = ax.ZLim;
        show(robot, q, 'Parent', ax, 'PreservePlot', false, 'FastUpdate', true, ...
            'Frames', 'off', 'Visuals', 'on', 'Collisions', 'off');
        ax.CameraPosition = savedCameraPosition;
        ax.CameraTarget = savedCameraTarget;
        ax.CameraUpVector = savedCameraUpVector;
        ax.CameraViewAngle = savedCameraViewAngle;
        ax.XLim = savedXLim;
        ax.YLim = savedYLim;
        ax.ZLim = savedZLim;
        updateControls();
        updateCollisionIndicator(false);
        drawnow limitrate nocallbacks;
    end

    function updateControls()
        for k = 1:jointCount
            % The slider handle itself is confined to its URDF range. The
            % numeric readout and q remain the exact displayed angle.
            if isfinite(q(k))
                controls(k).slider.Value = clamp(q(k), limits(k, 1), limits(k, 2));
            end
            controls(k).edit.String = sprintf('%.5f', q(k));
            controls(k).urdf.String = sprintf('URDF %+.4f rad (%+.1f deg)', q(k), rad2deg(q(k)));
            controls(k).relative.String = sprintf('Rel %+.4f rad (%+.1f deg)', q(k) - qZero(k), rad2deg(q(k) - qZero(k)));
            controls(k).direction.Value = directionSigns(k) < 0;
        end
    end

    function updateModeControls()
        if calibrationMode
            modeText.String = 'CALIBRATION MODE | frames are read but do not move the model';
            modeText.ForegroundColor = [0.65 0.25 0.05];
            controlEnable = 'on';
            captureEnable = 'on';
            saveEnable = 'on';
        else
            modeText.String = 'LIVE TRACKING | Ctrl+Alt+Shift+Z enters calibration mode';
            if imuMode
                modeText.String = 'IMU 7-axis IK | fixed calibrated zero | J7 center target';
            end
            modeText.ForegroundColor = [0.08 0.35 0.12];
            controlEnable = 'off';
            captureEnable = 'off';
            saveEnable = 'off';
        end
        for k = 1:jointCount
            controls(k).slider.Enable = controlEnable;
            controls(k).edit.Enable = controlEnable;
            controls(k).direction.Enable = controlEnable;
        end
        if ~offlineMode && ~latestRawValid
            captureEnable = 'off';
        end
        captureButton.Enable = captureEnable;
        saveButton.Enable = saveEnable;
    end

    function toggleCalibrationMode()
        if offlineMode || imuMode
            return;
        end
        calibrationMode = ~calibrationMode;
        updateModeControls();
        if ~calibrationMode && latestRawValid
            applyLatestPose();
        end
    end

    function directionChanged(index, source)
        directionSigns(index) = 1 - 2 * double(source.Value ~= 0);
        if calibrationMode && latestRawValid
            applyLatestPose();
        end
    end

    function connectJLink(varargin)
        stopTelemetryTimer();
        closeByteSource();
        parseBuffer = zeros(1, 0, 'uint8');
        latestRawValid = false;
        updateModeControls();
        statusText.ForegroundColor = [0.08 0.35 0.12];
        statusText.String = 'Connecting to RTT Channel 1...';
        drawnow limitrate;
        try
            byteSource = arm_jlink_byte_source('Device', 'STM32F407IG', ...
                'Interface', 'SWD', 'SpeedKHz', 4000, 'Channel', 1, ...
                'AutoReleaseProbe', false);
            telemetryTimer = timer('ExecutionMode', 'fixedSpacing', ...
                'Period', 0.05, 'BusyMode', 'drop', 'TimerFcn', @readJLinkBytes);
            start(telemetryTimer);
            statusText.String = 'RTT Channel 1 connected; waiting for valid frames.';
        catch connectError
            closeByteSource();
            statusText.ForegroundColor = [0.75 0.10 0.10];
            statusText.String = ['J-Link unavailable: ' connectError.message];
        end
        updateModeControls();
    end

    function readJLinkBytes(~, ~)
        if ~isgraphics(fig) || isempty(byteSource)
            return;
        end
        try
            bytes = byteSource.readAvailable();
            [samples, sequences, ~, parseBuffer, ~, statuses] = ...
                parse_board_link_bytes(parseBuffer, bytes);
            if ~isempty(samples)
                acceptedFrameCount = acceptedFrameCount + size(samples, 1);
                latestRaw = samples(end, 1:jointCount);
                latestSequence = sequences(end);
                latestStatus = statuses(end);
                latestRawValid = true;
                lastRawFrameClock = tic;
                if ~calibrationMode
                    applyLatestPose();
                end
                updateModeControls();
            end
            if latestRawValid
                frameAge = toc(lastRawFrameClock);
                if frameAge <= 1.0
                    statusText.ForegroundColor = [0.08 0.35 0.12];
                    statusText.String = sprintf('RTT CH1 | %u frames | seq %u | state 0x%08X', ...
                        acceptedFrameCount, latestSequence, latestStatus);
                else
                    statusText.ForegroundColor = [0.75 0.35 0.05];
                    statusText.String = sprintf('RTT CH1 stale: no frame for %.1f s', frameAge);
                end
            end
        catch readError
            statusText.ForegroundColor = [0.75 0.10 0.10];
            statusText.String = ['RTT read failed: ' readError.message];
            stopTelemetryTimer();
            closeByteSource();
        end
    end

    function applyLatestPose()
        q = qZero + directionSigns .* (latestRaw - qRawZero);
        updateView();
    end

    function updateCollisionIndicator(forceCheck)
        % This is a visual diagnostic only: it never blocks a frame, changes
        % q, or sends a modified configuration back to the controller.
        if nargin < 1
            forceCheck = false;
        end
        if any(~isfinite(q))
            collisionCheckClock = [];
            collisionCheckAvailable = false;
            collisionCheckMessage = '关节数据含 NaN/Inf';
            collisionIndicator.String = ['X  ' collisionCheckMessage];
            collisionIndicator.ForegroundColor = [1 1 1];
            collisionIndicator.BackgroundColor = [0.72 0.02 0.02];
            return;
        end

        outOfRange = find(q < limits(:, 1).' - 1e-5 | q > limits(:, 2).' + 1e-5);
        shouldCheck = forceCheck || isempty(collisionCheckClock) || toc(collisionCheckClock) >= 0.10;
        if shouldCheck
            collisionCheckClock = tic;
            try
                % Use URDF collision meshes, ignore adjacent links at their
                % designed joint interfaces, and stop at the first collision.
                collisionDetected = checkCollision(robot, q, ...
                    'IgnoreSelfCollision', true, 'Exhaustive', false);
                collisionDetected = any(collisionDetected(:));
                collisionCheckAvailable = true;
                collisionCheckMessage = '';
            catch firstError
                % Older Robotics System Toolbox releases may not expose the
                % Exhaustive option; retry the supported self-collision form.
                try
                    collisionDetected = checkCollision(robot, q, ...
                        'IgnoreSelfCollision', true);
                    collisionDetected = any(collisionDetected(:));
                    collisionCheckAvailable = true;
                    collisionCheckMessage = '';
                catch secondError
                    collisionCheckAvailable = false;
                    collisionDetected = false;
                    collisionCheckMessage = secondError.message;
                    if isempty(collisionCheckMessage)
                        collisionCheckMessage = firstError.message;
                    end
                end
            end
        end

        if collisionCheckAvailable && collisionDetected
            labels = {'X  检测到自碰撞'};
            if ~isempty(outOfRange)
                labels{end + 1} = ['URDF 限位超出: ' formatJointIndices(outOfRange)]; %#ok<AGROW>
            end
            collisionIndicator.String = labels;
            collisionIndicator.ForegroundColor = [1 1 1];
            collisionIndicator.BackgroundColor = [0.72 0.02 0.02];
            collisionIndicator.TooltipString = '按 URDF 碰撞网格检测到机械臂自碰撞；MATLAB 仍原样显示数据，不执行拦截。';
        elseif ~collisionCheckAvailable
            labels = {'!  碰撞检测不可用'};
            if ~isempty(outOfRange)
                labels{end + 1} = ['URDF 限位超出: ' formatJointIndices(outOfRange)]; %#ok<AGROW>
            end
            collisionIndicator.String = labels;
            collisionIndicator.ForegroundColor = [1 1 1];
            collisionIndicator.BackgroundColor = [0.62 0.32 0.02];
            collisionIndicator.TooltipString = collisionCheckMessage;
        elseif ~isempty(outOfRange)
            collisionIndicator.String = {'!  关节角超 URDF 限位', formatJointIndices(outOfRange)};
            collisionIndicator.ForegroundColor = [1 1 1];
            collisionIndicator.BackgroundColor = [0.78 0.28 0.02];
            collisionIndicator.TooltipString = '实时角度未被裁剪；只显示超限状态。';
        else
            collisionIndicator.String = '✓  无自碰撞 / 限位正常';
            collisionIndicator.ForegroundColor = [1 1 1];
            collisionIndicator.BackgroundColor = [0.05 0.48 0.16];
            collisionIndicator.TooltipString = ...
                '只检查 URDF 碰撞网格的机械臂自碰撞；不检查外部环境，也不拦截或修改关节数据。';
        end
    end

    function labels = formatJointIndices(indices)
        labels = cell(size(indices));
        for index = 1:numel(indices)
            labels{index} = sprintf('J%d', indices(index));
        end
        labels = strjoin(labels, ', ');
    end

    function stopTelemetryTimer()
        if ~isempty(telemetryTimer)
            try
                if isvalid(telemetryTimer)
                    stop(telemetryTimer);
                    delete(telemetryTimer);
                end
            catch
            end
            telemetryTimer = [];
        end
    end

    function closeByteSource()
        if ~isempty(byteSource)
            try
                byteSource.close();
            catch
            end
            byteSource = [];
        end
    end

    function closeFigure(~, ~)
        if isvalid(fig)
            stopTelemetryTimer();
            closeByteSource();
            delete(fig);
        end
    end
end

function enableNewArmCameraControls(fig, ax, workspaceRadius, calibrationHotkey)
%ENABLENEWARMCAMERACONTROLS Add the same camera interaction as old viewer.
%   Left drag: free orbit; middle drag: horizontal orbit about +Z; wheel:
%   zoom. V cycles views, 1..9/0 selects a view, F fits, H/Home resets.
    viewAzimuth = [0 180 90 -90 45 135 -135 -45 225 315];
    viewElevation = [0 0 0 0 25 25 25 25 55 -55];
    viewNames = {'正视','后视','左视','右视','前右','前左','后左','后右','俯视','仰视'};
    currentView = 5;
    activeDragMode = '';
    lastMousePoint = [0 0];
    mainDirection = [1 -1 0.65];
    mainDirection = mainDirection / norm(mainDirection);
    mainHorizontal = [mainDirection(1) mainDirection(2) 0];
    mainHorizontal = mainHorizontal / norm(mainHorizontal);
    fixedLights = findall(ax, 'Type', 'light');
    % Built-in interaction modes can otherwise take over the same callbacks.
    rotate3d(fig, 'off');
    pan(fig, 'off');
    zoom(fig, 'off');
    disableDefaultInteractivity(ax);
    ax.Toolbar.Visible = 'off';

    axesPosition = get(ax, 'Position');
    viewLabel = annotation(fig, 'textbox', ...
        [axesPosition(1) + 0.012, axesPosition(2) + axesPosition(4) - 0.055, 0.18, 0.04], ...
        'String', '', 'Interpreter', 'none', 'FontSize', 10, ...
        'FontWeight', 'bold', 'Color', [0.10 0.10 0.10], ...
        'BackgroundColor', [1 1 1], 'EdgeColor', [0.45 0.45 0.45], ...
        'Margin', 4, 'FitBoxToText', 'on');
    if isprop(viewLabel, 'HitTest')
        viewLabel.HitTest = 'off';
    end
    if isprop(viewLabel, 'PickableParts')
        viewLabel.PickableParts = 'none';
    end

    set(fig, 'WindowButtonDownFcn', @onMouseDown, ...
        'WindowButtonMotionFcn', @onMouseMove, ...
        'WindowButtonUpFcn', @onMouseUp, ...
        'WindowScrollWheelFcn', @onMouseWheel, ...
        'WindowKeyPressFcn', @onKeyPress);
    setappdata(fig, 'ArmCameraInteracting', false);
    setappdata(fig, 'ArmRefreshLighting', @refreshFixedLights);
    setappdata(fig, 'ArmResetCamera', @() applyView(5));
    applyView(currentView);

    function onKeyPress(~, event)
        if strcmpi(event.Key, 'z') && ...
                all(ismember({'control', 'alt', 'shift'}, event.Modifier))
            calibrationHotkey();
            return;
        end
        focused = fig.CurrentObject;
        if isgraphics(focused, 'uicontrol') && strcmp(focused.Style, 'edit')
            return;
        end
        requested = [];
        if strcmpi(event.Key, 'v')
            requested = mod(currentView, 10) + 1;
        elseif strcmpi(event.Key, 'f')
            fitCamera();
            return;
        elseif strcmpi(event.Key, 'r')
            if isappdata(fig, 'ArmForceRefresh')
                refreshFunction = getappdata(fig, 'ArmForceRefresh');
                if isa(refreshFunction, 'function_handle')
                    refreshFunction();
                end
            end
            return;
        elseif strcmpi(event.Key, 'h') || strcmpi(event.Key, 'home')
            requested = 5;
        elseif ~isempty(event.Character)
            character = char(event.Character);
            if isscalar(character) && character >= '1' && character <= '9'
                requested = double(character - '0');
            elseif isequal(character, '0')
                requested = 10;
            end
        end
        if ~isempty(requested)
            applyView(requested);
        end
    end

    function applyView(index)
        if ~isgraphics(ax)
            return;
        end
        currentView = index;
        target = mean([ax.XLim; ax.YLim; ax.ZLim], 2).';
        if index == 5
            camtarget(ax, target);
            campos(ax, target + 3.2 * workspaceRadius * mainDirection);
        else
            view(ax, viewAzimuth(index), viewElevation(index));
            camtarget(ax, target);
        end
        camup(ax, [0 0 1]);
        ax.CameraUpVectorMode = 'manual';
        fitCamera();
        if isgraphics(viewLabel)
            viewLabel.String = sprintf('视图 %02d | %s', index, viewNames{index});
        end
        refreshFixedLights();
        drawnow limitrate nocallbacks;
    end

    function fitCamera()
        if ~isgraphics(ax)
            return;
        end
        target = mean([ax.XLim; ax.YLim; ax.ZLim], 2).';
        ax.Projection = 'orthographic';
        camtarget(ax, target);
        ax.CameraViewAngleMode = 'auto';
        drawnow nocallbacks;
        ax.CameraViewAngle = min(160, 1.10 * ax.CameraViewAngle);
        ax.CameraViewAngleMode = 'manual';
        refreshFixedLights();
    end

    function onMouseDown(~, ~)
        if ~isPointerInsideAxes()
            return;
        end
        if strcmp(fig.SelectionType, 'normal')
            activeDragMode = 'free';
        elseif strcmp(fig.SelectionType, 'extend')
            activeDragMode = 'horizontal';
        else
            return;
        end
        setappdata(fig, 'ArmCameraInteracting', true);
        lastMousePoint = fig.CurrentPoint;
        fig.Pointer = 'fleur';
    end

    function onMouseMove(~, ~)
        if isempty(activeDragMode) || ~isgraphics(ax)
            return;
        end
        currentPoint = fig.CurrentPoint;
        delta = currentPoint - lastMousePoint;
        lastMousePoint = currentPoint;
        if strcmp(activeDragMode, 'free')
            camorbit(ax, -0.30 * delta(1), -0.30 * delta(2), 'camera');
        else
            rotateAroundZ(-0.30 * delta(1));
        end
        refreshFixedLights();
        drawnow limitrate nocallbacks;
    end

    function onMouseUp(~, ~)
        activeDragMode = '';
        if isgraphics(fig)
            setappdata(fig, 'ArmCameraInteracting', false);
            fig.Pointer = 'arrow';
        end
    end

    function onMouseWheel(~, event)
        if ~isPointerInsideAxes()
            return;
        end
        camzoom(ax, 1.12 ^ (-event.VerticalScrollCount));
        drawnow limitrate nocallbacks;
    end

    function rotateAroundZ(angleDegrees)
        target = ax.CameraTarget;
        offset = ax.CameraPosition - target;
        angle = deg2rad(angleDegrees);
        c = cos(angle);
        s = sin(angle);
        rotated = [c * offset(1) - s * offset(2), ...
                   s * offset(1) + c * offset(2), offset(3)];
        campos(ax, target + rotated);
        camup(ax, [0 0 1]);
    end

    function refreshFixedLights()
        if ~isgraphics(ax)
            return;
        end
        if numel(fixedLights) < 2 || ~all(isgraphics(fixedLights))
            installCameraLights();
        end
        direction = ax.CameraPosition - ax.CameraTarget;
        direction(3) = 0;
        if norm(direction) < eps
            direction = mainHorizontal;
        end
        direction = direction / norm(direction);
        positive = direction + [0 0 0.65];
        negative = -direction + [0 0 0.45];
        positive = positive / norm(positive);
        negative = negative / norm(negative);
        if numel(fixedLights) >= 2
            fixedLights(1).Position = positive;
            fixedLights(2).Position = negative;
        end
    end

    function installCameraLights()
        oldLights = findall(ax, 'Type', 'light');
        if ~isempty(oldLights)
            delete(oldLights);
        end
        fixedLights = gobjects(1, 2);
        fixedLights(1) = light(ax, 'Style', 'infinite', 'Color', [1 1 1]);
        fixedLights(2) = light(ax, 'Style', 'infinite', 'Color', [0.58 0.66 0.86]);
    end

    function inside = isPointerInsideAxes()
        if ~isgraphics(fig) || ~isgraphics(ax)
            inside = false;
            return;
        end
        point = fig.CurrentPoint;
        rect = getpixelposition(ax, true);
        inside = point(1) >= rect(1) && point(1) <= rect(1) + rect(3) && ...
            point(2) >= rect(2) && point(2) <= rect(2) + rect(4);
    end
end

function [bounds, radius] = estimateWorkspaceBounds(robot, limits)
%ESTIMATEWORKSPACEBOUNDS Estimate a compact, fixed visual motion envelope.
%   Deterministic low-discrepancy samples explore the joint ranges, including
%   interior angles of full-turn joints. Coordinate searches then refine the
%   six box faces. This is a display estimate, not a certified reachability
%   bound; mesh boxes and 15 mm padding allow a small visual margin.
    jointCount = size(limits, 1);
    bodyNames = cell(1, robot.NumBodies);
    bodyCorners = cell(1, robot.NumBodies);
    for bodyIndex = 1:robot.NumBodies
        bodyNames{bodyIndex} = robot.Bodies{bodyIndex}.Name;
        bodyCorners{bodyIndex} = importedVisualBounds(robot.Bodies{bodyIndex});
    end

    lower = limits(:, 1).';
    span = (limits(:, 2) - limits(:, 1)).';
    primeBases = primes(max(20, 8 * jointCount));
    sampleCount = 768;
    samples = zeros(sampleCount + 3, jointCount);
    samples(1, :) = clampVector(homeConfiguration(robot), lower, lower + span);
    samples(2, :) = lower;
    samples(3, :) = lower + span;
    for sample = 1:sampleCount
        for jointIndex = 1:jointCount
            code = sample;
            fraction = 1 / primeBases(jointIndex);
            value = 0;
            while code > 0
                value = value + mod(code, primeBases(jointIndex)) * fraction;
                code = floor(code / primeBases(jointIndex));
                fraction = fraction / primeBases(jointIndex);
            end
            samples(sample + 3, jointIndex) = lower(jointIndex) + span(jointIndex) * value;
        end
    end

    bestScores = -inf(1, 6);
    bestConfigurations = zeros(6, jointCount);
    for sample = 1:size(samples, 1)
        scores = envelopeScores(samples(sample, :));
        improved = scores > bestScores;
        bestScores(improved) = scores(improved);
        bestConfigurations(improved, :) = repmat(samples(sample, :), nnz(improved), 1);
    end
    for face = 1:6
        candidate = bestConfigurations(face, :);
        step = span / 8;
        for sweep = 1:9
            for jointIndex = 1:jointCount
                for direction = [-1 1]
                    trial = candidate;
                    trial(jointIndex) = clamp(candidate(jointIndex) + ...
                        direction * step(jointIndex), lower(jointIndex), ...
                        lower(jointIndex) + span(jointIndex));
                    scores = envelopeScores(trial);
                    if scores(face) > bestScores(face)
                        candidate = trial;
                    end
                    improved = scores > bestScores;
                    bestScores(improved) = scores(improved);
                    bestConfigurations(improved, :) = repmat(trial, nnz(improved), 1);
                end
            end
            step = step / 2;
        end
    end

    margin = 0.015;
    bounds = [-bestScores(1:3).' - margin, bestScores(4:6).' + margin];
    radius = max(diff(bounds, 1, 2)) / 2;

    function scores = envelopeScores(configuration)
        minimumPoint = [0 0 0];
        maximumPoint = [0 0 0];
        for linkIndex = 1:numel(bodyNames)
            transform = getTransform(robot, configuration, bodyNames{linkIndex});
            worldPoints = (transform(1:3, 1:3) * bodyCorners{linkIndex}.')' + ...
                transform(1:3, 4).';
            minimumPoint = min(minimumPoint, min(worldPoints, [], 1));
            maximumPoint = max(maximumPoint, max(worldPoints, [], 1));
        end
        scores = [-minimumPoint maximumPoint];
    end
end

function styleModelGraphics(ax)
%STYLEMODELGRAPHICS Keep STL facet shading and restore visible CAD relief.
    patches = findall(ax, 'Type', 'patch');
    if isempty(patches)
        return;
    end
    set(patches, 'FaceColor', [0.62 0.69 0.82], ...
        'EdgeColor', 'none', 'FaceLighting', 'flat', ...
        'BackFaceLighting', 'lit', 'AmbientStrength', 0.28, ...
        'DiffuseStrength', 0.82, 'SpecularStrength', 0.20, ...
        'SpecularExponent', 24);
end

function corners = importedVisualBounds(body)
%IMPORTEDVISUALBOUNDS Return body-local corners enclosing its visual meshes.
    minimumPoint = [inf inf inf];
    maximumPoint = [-inf -inf -inf];
    visuals = body.getVisual();
    for index = 1:numel(visuals)
        if isempty(visuals(index).Triangulation)
            continue;
        end
        points = double(visuals(index).Triangulation.Points);
        scale = double(visuals(index).Scale(:).');
        if numel(scale) ~= 3
            scale = [1 1 1];
        end
        points = points .* scale;
        tform = double(visuals(index).Tform);
        points = (tform(1:3, 1:3) * points.').';
        points = points + tform(1:3, 4).';
        if ~isempty(points)
            minimumPoint = min(minimumPoint, min(points, [], 1));
            maximumPoint = max(maximumPoint, max(points, [], 1));
        end
    end
    if any(~isfinite(minimumPoint)) || any(~isfinite(maximumPoint))
        corners = zeros(8, 3);
    else
        corners = makeBoxCorners(minimumPoint, maximumPoint);
    end
end

function installFixedLighting(ax)
%INSTALLFIXEDLIGHTING Use two soft fixed lights to reveal mesh shape.
    oldLights = findall(ax, 'Type', 'light');
    if ~isempty(oldLights)
        delete(oldLights);
    end
    light(ax, 'Style', 'infinite', 'Position', [0.55 -0.80 1.20], 'Color', [1 1 1]);
    light(ax, 'Style', 'infinite', 'Position', [-0.70 0.50 0.65], 'Color', [0.62 0.70 0.90]);
    if isprop(ax, 'AmbientLightColor')
        ax.AmbientLightColor = [0.30 0.30 0.30];
    end
end

function configureAxes(ax, workspaceBounds)
%CONFIGUREAXES Configure the full workspace/grid once after the first show.
    ax.Color = [0.96 0.97 0.99];
    ax.XColor = [0.18 0.20 0.23];
    ax.YColor = [0.18 0.20 0.23];
    ax.ZColor = [0.18 0.20 0.23];
    ax.GridColor = [0.55 0.58 0.62];
    ax.GridAlpha = 0.22;
    ax.LineWidth = 0.8;
    grid(ax, 'on');
    box(ax, 'on');
    axis(ax, 'equal');
    axis(ax, 'vis3d');
    ax.XLim = workspaceBounds(1, :);
    ax.YLim = workspaceBounds(2, :);
    ax.ZLim = workspaceBounds(3, :);
    ax.XLimMode = 'manual';
    ax.YLimMode = 'manual';
    ax.ZLimMode = 'manual';
    xlabel(ax, 'X forward (m)', 'Color', [0.12 0.12 0.12]);
    ylabel(ax, 'Y (m)', 'Color', [0.12 0.12 0.12]);
    zlabel(ax, 'Z up (m)', 'Color', [0.12 0.12 0.12]);
    title(ax, 'Z up | X forward', 'Color', [0.12 0.12 0.12]);
end

function robot = applyDisplayFrame(sourceRobot)
%APPLYDISPLAYFRAME Mount the entire imported tree in a fixed display frame.
%   Rx(pi) preserves +X and maps CAD -Z to viewer +Z (determinant +1).
%   ReplaceBase=false retains the imported base meshes. Both extra joints
%   are fixed, so the seven movable joint names, order and limits are intact.
    robot = rigidBodyTree('DataFormat', 'row', ...
        'MaxNumBodies', sourceRobot.NumBodies + 2);
    robot.BaseName = 'viewer_world';
    mount = rigidBody('viewer_mount');
    mount.Joint = rigidBodyJoint('viewer_mount_fixed', 'fixed');
    setFixedTransform(mount.Joint, diag([1 -1 -1 1]));
    addBody(robot, mount, robot.BaseName);
    addSubtree(robot, mount.Name, sourceRobot, 'ReplaceBase', false);
end

function corners = makeBoxCorners(minimumVertex, maximumVertex)
%MAKEBOXCORNERS Return the eight corners of an axis-aligned 3-D box.
    [x, y, z] = ndgrid([minimumVertex(1) maximumVertex(1)], ...
        [minimumVertex(2) maximumVertex(2)], [minimumVertex(3) maximumVertex(3)]);
    corners = [x(:), y(:), z(:)];
end

function [names, limits] = movableJointInfo(robot)
%MOVABLEJOINTINFO Return names and limits from the imported rigidBodyTree.
    names = {};
    limits = zeros(0, 2);
    for bodyIndex = 1:robot.NumBodies
        body = robot.Bodies{bodyIndex};
        joint = body.Joint;
        if strcmpi(joint.Type, 'revolute') || strcmpi(joint.Type, 'prismatic')
            names{end+1} = joint.Name; %#ok<AGROW>
            limits(end+1, :) = joint.PositionLimits; %#ok<AGROW>
        end
    end
end

function result = clamp(value, minimum, maximum)
%CLAMP Limit one scalar to an inclusive interval.
    result = min(max(value, minimum), maximum);
end

function result = clampVector(value, minimum, maximum)
%CLAMPVECTOR Limit a vector elementwise to inclusive intervals.
    result = min(max(value, minimum), maximum);
end
