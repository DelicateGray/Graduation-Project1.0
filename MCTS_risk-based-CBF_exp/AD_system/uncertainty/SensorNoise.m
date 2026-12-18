function [noised_state]=SensorNoise(state)

X     = state(1);
Y     = state(2);
Psi   = state(3);
Vx    = state(4);
Vy    = state(5);
gamma = state(6);

X_noise     = X + 0*randn(1,1);
Y_noise     = Y + 0*randn(1,1);
Psi_noise   = Psi + 0*randn(1,1);
Vx_noise    = Vx + 1*randn(1,1);
Vy_noise    = Vy + 1*randn(1,1);
gamma_noise = gamma + 1*randn(1,1);

noised_state=[X_noise,Y_noise,Psi_noise,Vx_noise,Vy_noise,gamma_noise];

end