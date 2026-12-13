function P = parametros_planta()
%% =========================================================================
%  PARAMETROS_PLANTA  Fonte UNICA de parametros do projeto (tanques acoplados)
%  Projeto Interdisciplinar de Controle e Automacao 2 - UFRPE / UABJ
% =========================================================================
%  Uso:  P = parametros_planta();
%
%  Todas as etapas de tanques_principal.m e o Simulink 'tanques_simu.slx'
%  leem os parametros daqui. Para mudar a bancada, mude SO este arquivo.
%
%  Medidas reais levantadas na bancada:
%    - Tanques: 23 (alt.) x 10 (base) x 6,3 (larg.) cm -> A = 63,0 cm^2
%    - Altura util: 22,0 cm -> Vmax = 1386 cm^3 (1,386 L)
%    - Mangueira Festo PUN-H-6X1 (ext. 6 mm / parede 1 mm -> int. 4 mm)
%    - Desnivel vertical da base de TK-101 ate TK-102: h_queda = 11,0 cm
%    - Altura manometrica aproximada das bombas: 66 cm (M-101) e 42 cm (M-102)
% =========================================================================

%% 1. GEOMETRIA DOS TANQUES
P.g     = 981.0;            % Aceleracao da gravidade [cm/s^2]
P.A1    = 63.0;             % Area da secao de TK-101 (6,3 x 10 cm) [cm^2]
P.A2    = 63.0;             % Area da secao de TK-102 (6,3 x 10 cm) [cm^2]
P.hmax  = 22.0;             % Altura util maxima dos tanques [cm]
P.Vmax  = P.A1 * P.hmax;    % Volume util (1386 cm^3) [cm^3]

%% 2. ESCOAMENTO TK-101 -> TK-102 (TORRICELLI PELA MANGUEIRA)
P.D12     = 0.40;                      % Diametro interno da mangueira [cm]
P.a12     = pi * P.D12^2 / 4;          % Area do orificio [cm^2]
P.h_queda = 11.0;                      % Desnivel base TK-101 -> TK-102 [cm]
P.Cd      = 0.40;                      % Coef. de descarga (inclui perda na mangueira)
P.h_zm1   = 0.30;                      % Zona morta na base de TK-101 (cola) [cm]
P.h_zm2   = 0.30;                      % Zona morta na base de TK-102 (cola) [cm]
P.C12     = P.Cd * P.a12 * sqrt(2 * P.g);   % q12 = C12*sqrt(h1 - h_zm1 + h_queda)

%% 3. BOMBAS M-101 E M-102 (PWM 0 a 100 %, fonte 10 V)
P.t_ench1 = 27.07;                     % Tempo p/ encher Vmax com M-101 a 100 % [s]
P.t_ench2 = 57.29;                     % Tempo p/ encher Vmax com M-102 a 100 % [s]
P.Qmax1   = P.Vmax / P.t_ench1;        % Vazao maxima M-101 [cm^3/s]
P.Qmax2   = P.Vmax / P.t_ench2;        % Vazao maxima M-102 [cm^3/s]
P.u_zm1   = 25.0;                      % Zona morta de PWM da M-101 [%]
P.u_zm2   = 25.0;                      % Zona morta de PWM da M-102 [%]
P.Kb_pwm1 = P.Qmax1 / (100 - P.u_zm1); % Q1 = Kb_pwm1*max(u1 - u_zm1, 0) [cm^3/(s.%)]
P.Kb_pwm2 = P.Qmax2 / (100 - P.u_zm2); % Q2 = Kb_pwm2*max(u2 - u_zm2, 0) [cm^3/(s.%)]

%% 4. CLP / SIMULACAO
P.Ts     = 0.1;                        % Periodo de amostragem do CLP [s]
P.modelo = 'tanques_simu';             % Simulink unico do projeto

%% 5. PONTO DE OPERACAO NOMINAL (linearizacao e sintonia teorica)
P.h10 = 10.0;                          % Nivel nominal de TK-101 [cm]
P.h20 = 10.0;                          % Nivel nominal de TK-102 [cm]
% Atrasos efetivos estimados (amostragem + ZOH + inercia bomba/agua), usados
% nos metodos FOPDT/SIMC da sintonia teorica. Na bancada, o atraso real sai
% da identificacao MQ (Etapa 3).
P.theta1_nom = 2.0;                    % [s]
P.theta2_nom = 1.0;                    % [s]

%% 6. CONTROLADORES ATUALMENTE GRAVADOS NO CLP DELTA (forma Kp, Ki, Kd)
%  Convencao: Ki = Kp/Ti [1/s] e Kd = Kp*Td [s]
P.clp1 = criar_pid_kikd(2.54, 0.135, 1.23, 'CLP Delta atual');
P.clp2 = criar_pid_kikd(5.73, 0.290, 2.60, 'CLP Delta atual');

%% 7. CENARIO PADRAO DE MALHA FECHADA (usado nas Etapas 2, 4 e 5)
%  Matrizes [tempo, valor]: o valor vale a partir daquele instante.
P.cen.Tsim = 450.0;
P.cen.h1_0 = 6.0;                      % Nivel inicial (equilibrio) TK-101 [cm]
P.cen.h2_0 = 6.0;                      % Nivel inicial (equilibrio) TK-102 [cm]
P.cen.sp1  = [0, 6.0; 20, 9.5; 300, 7.5];
P.cen.sp2  = [0, 6.0; 160, 10.0; 340, 7.0];
P.cen.janela_Mp = 140;                 % Janela p/ medir sobressinal apos o degrau [s]

%% 8. DADOS EXPERIMENTAIS (Etapa 3) - nomes dos arquivos na pasta do projeto
P.dados.tk101_arquivo = 'dados_tk101_vtscada.csv';   % VTScada: degraus em M-101
P.dados.tk101_col     = struct('t', 1, 'mv', 4, 'pv', 5);
P.dados.tk101_resol   = 1.0;           % Resolucao da leitura de nivel no VTScada [cm]
P.dados.tk102_arquivo = 'tk-102_teste2.txt';         % Arduino: esvaziamento de TK-102
P.dados.tk102_u       = 80.0;          % PWM de M-102 aplicado no trecho [%]
P.dados.tk102_trecho  = [56.0, 101.0]; % Trecho limpo de esvaziamento [s]
P.dados.tk102_vazio   = 114.0;         % A partir deste instante o tanque esta vazio [s]
P.dados.tk102_Vsag    = 1.15;          % V1 abaixo disto = afundamento da fonte (descartar)
P.dados.Ts_arduino    = 0.05;          % Periodo de aquisicao do Arduino [s]
P.dados.V_faixa       = [1.5, 5.0];    % Tensao do sensor de 0 a hmax [V]
end

function c = criar_pid_kikd(Kp, Ki, Kd, nome)
% PID a partir de Kp, Ki, Kd (mesmos campos de criar_pid em tanques_principal.m)
    c = struct('Kp', Kp, 'Ti', Kp / Ki, 'Td', Kd / Kp, 'Ki', Ki, 'Kd', Kd, 'nome', nome);
end
