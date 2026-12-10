function intercambio_ros_m13(b)
% Adaptador discreto de Simulink. Intercambia un paquete por paso de Gazebo.
b.NumInputPorts = 1;
b.NumOutputPorts = 2;
b.InputPort(1).Dimensions = 8;
b.InputPort(1).DirectFeedthrough = false;
b.OutputPort(1).Dimensions = 97;
b.OutputPort(2).Dimensions = 320*192*3;
b.OutputPort(2).DatatypeID = 3;
b.SampleTimes = [.20 0];
b.SimStateCompliance = 'HasNoSimState';
b.RegBlockMethod('Start',@(x) sesion('start',x));
b.RegBlockMethod('Outputs',@(x) sesion('read',x));
b.RegBlockMethod('Update',@(x) sesion('write',x));
b.RegBlockMethod('Terminate',@(x) sesion('close',x));
end

function sesion(accion,b)
persistent nod odom laser camera pub tx pack rgb ultimo fin
switch accion
    case 'start'
        dom = str2double(getenv('ROS_DOMAIN_ID'));
        if isnan(dom), dom = 86; end
        nod = ros2node('/simulink_js6300',dom);
        base = "/aether/m13/";
        odom = ros2subscriber(nod,base+"odom","nav_msgs/Odometry",Depth=5);
        laser = ros2subscriber(nod,base+"scan","sensor_msgs/LaserScan",Depth=5);
        camera = ros2subscriber(nod,base+"camera/image_raw","sensor_msgs/Image",Depth=3);
        pub = ros2publisher(nod,base+"consigna_simulink","std_msgs/Float64MultiArray",Depth=8);
        tx = ros2message(pub);
        pack = zeros(97,1);
        rgb = zeros(320*192*3,1,'uint8');
        ultimo = -1;
        fprintf('ROS 2 lista: odometría, LiDAR y cámara.\n');
        fin = false;
    case 'read'
        if ~fin
            espera = tic;
            o = odom.LatestMessage;
            while isempty(o) || segundos(o.header.stamp) <= ultimo+1e-8
                if toc(espera)>60, error('AETHER:M13:Clock','Gazebo no actualizó la odometría.'); end
                [recibido,ok] = receive(odom,2);
                if ok, o = recibido; end
            end
            t = segundos(o.header.stamp);
            if ultimo<0, fprintf('Primera odometría Gazebo %.3f s.\n',t); end
            ultimo = t;
            q = o.pose.pose.orientation;
            yaw = atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y^2+q.z^2));
            p = o.pose.pose.position;
            pack(1:6) = [t;p.x;p.y;yaw;Inf;Inf];
            pack(7:end) = -Inf;
            rgb(:) = 0;
            a = laser.LatestMessage;
            c = camera.LatestMessage;
            % DDS entrega tópicos independientes. Espera la observación de la
            % iteración en curso, manteniendo los sellos nativos.
            while toc(espera)<1 && (isempty(a) || isempty(c) || ...
                    t-segundos(a.header.stamp)>.25 || t-segundos(c.header.stamp)>.40)
                pause(.004);
                a = laser.LatestMessage;
                c = camera.LatestMessage;
            end
            if ~isempty(a) && numel(a.ranges)==91
                pack(5) = t-segundos(a.header.stamp);
                pack(7:end) = a.ranges;
            end
            if ~isempty(c) && numel(c.data)==numel(rgb) && strcmp(c.encoding,'rgb8')
                pack(6) = t-segundos(c.header.stamp);
                rgb(:) = c.data;
            end
        end
        b.OutputPort(1).Data = pack;
        b.OutputPort(2).Data = rgb;
    case 'write'
        if ~fin
            tx.data = double(b.InputPort(1).Data(:));
            send(pub,tx);
            if tx.data(1)<.42, fprintf('Primera consigna %.3f s.\n',tx.data(1)); end
            fin = tx.data(4)>=8;
        end
    case 'close'
        clear nod odom laser camera pub tx pack rgb ultimo fin
end
end

function t = segundos(s)
t = double(s.sec)+1e-9*double(s.nanosec);
end
