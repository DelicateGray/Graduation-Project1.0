function [y0_ref,y_ref,ye_ref] = fcn(x0,Vx_r)

global Reference;
global Predictive_Horizon
global pind

y0_ref=zeros(17,1);
y_ref=zeros(17*(50-1),1);
ye_ref=zeros(11,1);

Ts=0.05;

global_reference_X=Reference(1,:);
global_reference_Y=Reference(2,:);
global_reference_head=Reference(3,:);
global_reference_kappa=Reference(4,:);


vehicle_state=x0(1:2);


refInt=[global_reference_X;global_reference_Y];

[matchpoint,matchpoint_ind]=calculatematchpoint(vehicle_state,refInt,pind);

pind=matchpoint_ind;

X_ref=zeros(Predictive_Horizon,1);
Y_ref=zeros(Predictive_Horizon,1);
head_ref=zeros(Predictive_Horizon,1);
kappa_ref=zeros(Predictive_Horizon,1);
y_ref_2D=zeros(17,Predictive_Horizon-1);

dind=0;
for i=1:1:Predictive_Horizon
    dind=dind+round(Vx_r*Ts/0.1);
    ref_ind=matchpoint_ind+dind;
    X_ref(i)=global_reference_X(ref_ind);
    Y_ref(i)=global_reference_Y(ref_ind);
%     if vehicle_state(2) &gt; 1.9
%         Y_ref(i)=global_reference_Y(ref_ind)+3.7;
%     elseif vehicle_state(2) &lt;-1.9
%         Y_ref(i)=global_reference_Y(ref_ind)-3.7;
%     end
    head_ref(i)=global_reference_head(ref_ind);
    kappa_ref(i)=global_reference_kappa(ref_ind);
    if i==Predictive_Horizon
        ye_ref=[X_ref(i);Y_ref(i);head_ref(i);Vx_r;0;0;0;0;0;0;0];
    else
        y_ref_2D(:,i)=[X_ref(i);Y_ref(i);head_ref(i);Vx_r;zeros(13,1)];
    end
end
a=reshape(y_ref_2D,[],1);
y_ref(:,1)=a(:,1);
y0_ref=[x0;zeros(11,1)];

end
