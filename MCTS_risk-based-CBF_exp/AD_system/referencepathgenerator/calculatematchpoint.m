function [matchpoint,matchpoint_ind]=calculatematchpoint(vehicle_state,reference_path,pind)
searchnumber=20;
distance=zeros(1,searchnumber);
ref_X=reference_path(1,:);
ref_Y=reference_path(2,:);
for i=pind:pind+searchnumber-1
distance(1,i-pind+1)=sqrt((vehicle_state(1)-ref_X(i))^2+(vehicle_state(2)-ref_Y(i))^2);
end
[matchpoint_distance,ind]=min(distance);
matchpoint_ind=ind+pind-1;
matchpoint_X=ref_X(matchpoint_ind);
matchpoint_Y=ref_Y(matchpoint_ind);
matchpoint=[matchpoint_X,matchpoint_Y];


end