function tp_ur5e_couple

%% PARTIE I : INITIALISATION

%% 1. Parametres et configuration initiale

TIME_STEP = wb_robot_get_basic_time_step();
Te = TIME_STEP/1000;
Ltcp = 0.18;
vmax = 2;

theta_init = [0;-pi/2;pi/2;-pi/2;-pi/2;0];



%% 2. Moteurs et capteurs articulaires

noms = {'shoulder_pan_joint','shoulder_lift_joint','elbow_joint', ...
        'wrist_1_joint','wrist_2_joint','wrist_3_joint'};

motor = zeros(6,1);
sensor = zeros(6,1);
theta = zeros(6,1);
tau_max = zeros(6,1);

for i = 1:6

    motor(i) = wb_robot_get_device(noms{i});
    sensor(i) = wb_robot_get_device([noms{i} '_sensor']);

    wb_position_sensor_enable(sensor(i),TIME_STEP);

    wb_motor_set_velocity(motor(i), ...
        min(vmax,wb_motor_get_max_velocity(motor(i))));

    wb_motor_set_position(motor(i),theta_init(i));

    tau_max(i) = wb_motor_get_available_torque(motor(i));

end



%% 3. Pince et capteur de distance

noms_doigts = {'finger_1','finger_2','finger_middle'};

finger = zeros(3,1);
ouvert = zeros(3,1);
ferme = zeros(3,1);

for i = 1:3

    finger(i) = wb_robot_get_device([noms_doigts{i} '_joint_1']);

    ouvert(i) = wb_motor_get_min_position(finger(i))+0.001;
    ferme(i) = min(0.85,wb_motor_get_max_position(finger(i))-0.001);

    wb_motor_set_velocity(finger(i), ...
        wb_motor_get_max_velocity(finger(i)));

    wb_motor_set_position(finger(i),ouvert(i));

end

for i = 1:2

    palm = wb_robot_get_device(sprintf('palm_finger_%d_joint',i));
    wb_motor_set_position(palm,0);

end

capteur = wb_robot_get_device('distance sensor');

wb_distance_sensor_enable(capteur,TIME_STEP);



%% 4. Atteinte de la configuration initiale

t_init = wb_robot_get_time();
theta_old = nan(6,1);

while true

    if wb_robot_step(TIME_STEP) == -1
        return;
    end

    for i = 1:6
        theta(i) = wb_position_sensor_get_value(sensor(i));
    end

    dtheta = (theta-theta_old)/Te;
    theta_old = theta;

    if norm(theta-theta_init,inf)<0.005 && ...
       norm(dtheta,inf)<0.02

        break;

    end

    if wb_robot_get_time()-t_init>20

        warning('Configuration initiale non atteinte.');
        return;

    end

end



%% 5. Position initiale

P0 = MGD(theta_init,Ltcp);

x0 = P0(1);
y0 = P0(2);
z0 = P0(3);

theta_old = theta;

t0 = wb_robot_get_time();



%% PARTIE II : PROGRAMME PRINCIPAL

while wb_robot_step(TIME_STEP) ~= -1


    %% BLOC 1 : Temps et mesures

    t = wb_robot_get_time()-t0;

    for i = 1:6
        theta(i) = wb_position_sensor_get_value(sensor(i));
    end

    dtheta = (theta-theta_old)/Te;
    theta_old = theta;

    distance = wb_distance_sensor_get_value(capteur);


    %% BLOC 2 : Modele geometrique direct

    P = MGD(theta,Ltcp);

    x = P(1);
    y = P(2);
    z = P(3);


    %====================================================
    %% BLOC 3 : A COMPLETER (partie ETUDIANT)
    % Commande par retour d'etat avec observateur CFO
    %
    % Ici, exemple d'un correcteur PD pour maintenir
    % le robot autour de sa configuration initiale.


    % Reference articulaire

    theta_ref = theta_init;


    % Gains du correcteur PD

    Kp = 2*[100;150;100;30;15;10];
    Kd = [10;15;10;2;1;0.5];


    % Erreur articulaire

    e = theta_ref-theta;


    % Loi de commande PD

    U = Kp.*e-Kd.*dtheta;


    % Couples articulaires [N.m]

    tau1 = U(1);
    tau2 = U(2);
    tau3 = U(3);
    tau4 = U(4);
    tau5 = U(5);
    tau6 = U(6);


    % Commande de la pince

    pince = true;













    %====================================================


    %% BLOC 4 : Vecteur des couples et saturation

    tau = [tau1;tau2;tau3;tau4;tau5;tau6];

    tau = min(max(tau,-tau_max),tau_max);


    %% BLOC 5 : Commande directe en couple

    % Attention : couple nul ne signifie pas robot immobile.

    for i = 1:6

        wb_motor_set_torque(motor(i),tau(i));

    end


    %% BLOC 6 : Commande de la pince

    for i = 1:3

        if pince

            wb_motor_set_position(finger(i),ouvert(i));

        else

            wb_motor_set_position(finger(i),ferme(i));

        end

    end

end

end