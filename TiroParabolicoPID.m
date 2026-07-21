function TiroParabolicoPID_Interactive()
    % --- CONFIGURACIÓN DE LA FIGURA PRINCIPAL ---
    fig = figure('Name', 'Simulador de Tiro Parabólico con Control PID Configurable', ...
                 'NumberTitle', 'off', 'Position', [100, 100, 1200, 600]);
             
    % --- EJES GRÁFICOS ---
    % Subplot 1: Campo de Tiro
    ax_sim = subplot('Position', [0.05, 0.1, 0.42, 0.82], 'Parent', fig);
    hold(ax_sim, 'on'); grid(ax_sim, 'on');
    title(ax_sim, 'Campo de Tiro (Haz clic para mover el Blanco)');
    xlabel(ax_sim, 'Distancia X (m)'); ylabel(ax_sim, 'Altura Y (m)');
    xlim(ax_sim, [0, 100]); ylim(ax_sim, [0, 60]);
    
    % Subplot 2: Respuesta PID
    ax_pid = subplot('Position', [0.53, 0.1, 0.28, 0.82], 'Parent', fig);
    hold(ax_pid, 'on'); grid(ax_pid, 'on');
    title(ax_pid, 'Ajuste del Ángulo \theta en Tiempo Real');
    xlabel(ax_pid, 'Iteración'); ylabel(ax_pid, 'Ángulo \theta (grados)');
    
    % --- PARÁMETROS INICIALES ---
    g = 9.81;            % Gravedad inicial (m/s^2)
    v0 = 35;             % Velocidad inicial (m/s)
    theta = 15;          % Ángulo inicial (grados)
    target = [70, 20];   % Blanco [X, Y]
    
    % Ganancias PID iniciales
    Kp = 0.40;
    Ki = 0.05;
    Kd = 0.10;
    
    % Variables de estado PID
    e_prev = 0;
    e_integral = 0;
    
    % --- ELEMENTOS GRÁFICOS DEL SIMULADOR ---
    h_target = plot(ax_sim, target(1), target(2), 'rx', 'MarkerSize', 14, 'LineWidth', 2.5);
    h_canon  = plot(ax_sim, [0, 6*cosd(theta)], [0, 6*sind(theta)], 'r-', 'LineWidth', 4);
    h_traj   = plot(ax_sim, 0, 0, 'b--', 'LineWidth', 1.5);
    
    % Historial para gráficas
    hist_theta = [];
    iter = 1;

    % --- INTERFAZ DE USUARIO (PANEL LATERAL DERECHO) ---
    pnl = uipanel('Title', ' Parámetros & Estado ', 'Position', [0.83, 0.05, 0.15, 0.90]);
    
    % -----------------------------------------------------------
    % NUEVO: MONITOR DE ERROR EN TIEMPO REAL
    % -----------------------------------------------------------
    uicontrol(pnl, 'Style', 'text', 'String', 'ERROR ACTUAL:', ...
              'Position', [10, 480, 140, 18], 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
          
    txt_error = uicontrol(pnl, 'Style', 'text', 'String', '0.00 m', ...
                          'Position', [10, 445, 140, 32], 'FontSize', 12, 'FontWeight', 'bold', ...
                          'BackgroundColor', [0.95, 0.95, 0.95], 'ForegroundColor', [0.8, 0, 0]);
    % -----------------------------------------------------------

    % Controles de Física
    uicontrol(pnl, 'Style', 'text', 'String', 'Velocidad (v0) [m/s]:', 'Position', [10, 410, 140, 18], 'HorizontalAlignment', 'left');
    txt_v0 = uicontrol(pnl, 'Style', 'edit', 'String', num2str(v0), 'Position', [10, 385, 140, 25], 'Callback', @updateParams);
    
    uicontrol(pnl, 'Style', 'text', 'String', 'Gravedad (g) [m/s²]:', 'Position', [10, 350, 140, 18], 'HorizontalAlignment', 'left');
    txt_g = uicontrol(pnl, 'Style', 'edit', 'String', num2str(g), 'Position', [10, 325, 140, 25], 'Callback', @updateParams);
    
    % Controles del PID
    uicontrol(pnl, 'Style', 'text', 'String', 'Proporcional (Kp):', 'Position', [10, 275, 140, 18], 'HorizontalAlignment', 'left');
    txt_Kp = uicontrol(pnl, 'Style', 'edit', 'String', num2str(Kp), 'Position', [10, 250, 140, 25], 'Callback', @updateParams);
    
    uicontrol(pnl, 'Style', 'text', 'String', 'Integral (Ki):', 'Position', [10, 215, 140, 18], 'HorizontalAlignment', 'left');
    txt_Ki = uicontrol(pnl, 'Style', 'edit', 'String', num2str(Ki), 'Position', [10, 190, 140, 25], 'Callback', @updateParams);
    
    uicontrol(pnl, 'Style', 'text', 'String', 'Derivativo (Kd):', 'Position', [10, 155, 140, 18], 'HorizontalAlignment', 'left');
    txt_Kd = uicontrol(pnl, 'Style', 'edit', 'String', num2str(Kd), 'Position', [10, 130, 140, 25], 'Callback', @updateParams);

    % Botón de Reinicio PID
    uicontrol(pnl, 'Style', 'pushbutton', 'String', 'Resetear PID', 'Position', [10, 50, 140, 35], 'Callback', @resetPID);

    % Evento para capturar clics en el campo de tiro
    set(fig, 'WindowButtonDownFcn', @actualizarBlanco);

    % --- BUCLE DE SIMULACIÓN Y CONTROL CONTINUO ---
    while ishandle(fig)
        % 1. Simulación de la Trayectoria
        t_flight = linspace(0, 2*v0*sind(theta)/g, 100);
        x_p = v0 * cosd(theta) * t_flight;
        y_p = v0 * sind(theta) * t_flight - 0.5 * g * t_flight.^2;
        
        valid_idx = y_p >= 0;
        x_p = x_p(valid_idx);
        y_p = y_p(valid_idx);
        
        % 2. Error de Impacto (en la posición X del blanco)
        [~, idx_x] = min(abs(x_p - target(1)));
        y_at_target_x = y_p(idx_x);
        error = target(2) - y_at_target_x;
        
        % -----------------------------------------------------------
        % ACTUALIZAR VISUALIZACIÓN DEL ERROR EN TIEMPO REAL
        % -----------------------------------------------------------
        set(txt_error, 'String', sprintf('%.2f m', error));
        
        % Cambiar de color si está suficientemente cerca (Tolerancia: < 0.5 m)
        if abs(error) < 0.5
            set(txt_error, 'ForegroundColor', [0, 0.6, 0]); % Verde (Acierto)
        else
            set(txt_error, 'ForegroundColor', [0.8, 0, 0]); % Rojo (Corrigiendo)
        end
        % -----------------------------------------------------------
        
        % 3. Algoritmo PID
        e_integral = e_integral + error;
        e_derivative = error - e_prev;
        
        u_pid = Kp * error + Ki * e_integral + Kd * e_derivative;
        
        % Aplicación de control al ángulo con límites físicos [5°, 85°]
        theta = max(5, min(85, theta + u_pid));
        e_prev = error;
        
        % 4. Renderizado
        set(h_canon, 'XData', [0, 6*cosd(theta)], 'YData', [0, 6*sind(theta)]);
        set(h_traj, 'XData', x_p, 'YData', y_p);
        
        % Graficar el punto de impacto instantáneo
        h_point = plot(ax_sim, x_p, y_p, 'b.', 'MarkerSize', 5);
        
        % Graficar respuesta del ángulo en el tiempo
        hist_theta(iter) = theta;
        plot(ax_pid, 1:iter, hist_theta, 'm-o', 'LineWidth', 1.2, 'MarkerSize', 3);
        
        drawnow;
        pause(0.08); % Tiempo entre disparos
        delete(h_point);
        
        iter = iter + 1;
    end

    % --- FUNCIONES CALLBACK ---
    function updateParams(~, ~)
        v0 = str2double(get(txt_v0, 'String'));
        g  = str2double(get(txt_g, 'String'));
        Kp = str2double(get(txt_Kp, 'String'));
        Ki = str2double(get(txt_Ki, 'String'));
        Kd = str2double(get(txt_Kd, 'String'));
        
        e_integral = 0; % Evita saltos por windup al cambiar parámetros
    end

    function resetPID(~, ~)
        e_integral = 0;
        e_prev = 0;
        hist_theta = [];
        iter = 1;
        cla(ax_pid);
        grid(ax_pid, 'on');
    end

    function actualizarBlanco(~, ~)
        cp = get(ax_sim, 'CurrentPoint');
        x_click = cp(1, 1);
        y_click = cp(1, 2);
        
        if x_click > 10 && x_click < 95 && y_click > 2 && y_click < 55
            target = [x_click, y_click];
            set(h_target, 'XData', target(1), 'YData', target(2));
            e_integral = 0;
        end
    end
end