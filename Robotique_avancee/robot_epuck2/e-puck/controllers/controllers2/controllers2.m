function controllers0

%% PARTIE I : PREPARATION DE L'ENVIRONNEMENT

%% 1. Parametres du robot et de la simulation

TIME_STEP = 64;
R = 0.020;
L = 0.052;
wmax = 7.536;

seuil_IR = 0.05;
seuil_ToF = 0.12;

IR_val = [67.19 104.09 120 158.03 234.93 383.84 ...
          601.46 1465.73 2133.33 4095];

IR_dist = [0.07 0.06 0.05 0.04 0.03 0.02 ...
           0.015 0.01 0.005 0];

ToF_val = [19.8 58.5 111 218.9 531.9 1052 1780.5 2000];
ToF_dist = [0 0.05 0.10 0.20 0.50 1.00 1.70 2.00];


%% 2. Declaration et activation des capteurs

ps = zeros(1,8);

for i = 1:8
    ps(i) = wb_robot_get_device(sprintf('ps%d',i-1));
    wb_distance_sensor_enable(ps(i),TIME_STEP);
end

tof = wb_robot_get_device('tof');
wb_distance_sensor_enable(tof,TIME_STEP);


%% 3. Declaration des actionneurs

motor_g = wb_robot_get_device('left wheel motor');
motor_d = wb_robot_get_device('right wheel motor');

wb_motor_set_position(motor_g,inf);
wb_motor_set_position(motor_d,inf);

wb_motor_set_velocity(motor_g,0);
wb_motor_set_velocity(motor_d,0);

led = zeros(1,8);

for i = 1:8
    led(i) = wb_robot_get_device(sprintf('led%d',i-1));
end


%% 4. Localisation exacte (Supervisor)

node = wb_supervisor_node_get_self();

d = zeros(1,8);


%% PARTIE II : PROGRAMME PRINCIPAL

while wb_robot_step(TIME_STEP) ~= -1

    %% BLOC 1 : Temps et etat du robot

    t = wb_robot_get_time();

    P = wb_supervisor_node_get_position(node);
    Q = wb_supervisor_node_get_orientation(node).';
    V = wb_supervisor_node_get_velocity(node);

    x = P(1);
    y = P(2);
    theta = atan2(Q(2,1),Q(1,1));

    v_mes = V(1)*cos(theta) + V(2)*sin(theta);
    w_mes = V(6);


    %% BLOC 2 : Distances aux obstacles

    for i = 1:8
        s = wb_distance_sensor_get_value(ps(i));
        d(i) = interp1(IR_val,IR_dist,min(4095,max(67.19,s)));
    end

    sToF = wb_distance_sensor_get_value(tof);
    dToF = interp1(ToF_val,ToF_dist,min(2000,max(19.8,sToF)));

    d0 = d(1);    d1 = d(2);
    d2 = d(3);    d3 = d(4);
    d4 = d(5);    d5 = d(6);
    d6 = d(7);    d7 = d(8);

    d_avant   = dToF;
    d_droite  = d2;
    d_gauche  = d5;
    d_arriere = min(d3,d4);


    %% BLOC 3 : Signalisation lumineuse

    clignotement = mod(t,0.5) < 0.25;

    wb_led_set(led(1),(d_avant<seuil_ToF)*clignotement);
    wb_led_set(led(3),(d_droite<seuil_IR)*clignotement);
    wb_led_set(led(5),(d_arriere<seuil_IR)*clignotement);
    wb_led_set(led(7),(d_gauche<seuil_IR)*clignotement);


    %==================================================
    %% BLOC 4 : CONTROLEUR HAUT NIVEAU (A COMPLETER)


    v = 0;
    w = 0;



    %==================================================


    %% BLOC 5 : Modele cinematique inverse

    wg = (v - L*w/2)/R;
    wd = (v + L*w/2)/R;

    facteur = max([1,abs(wg)/wmax,abs(wd)/wmax]);

    wg = wg/facteur;
    wd = wd/facteur;


    %% BLOC 6 : Commande des actionneurs

    wb_motor_set_velocity(motor_g,wg);
    wb_motor_set_velocity(motor_d,wd);

end
end