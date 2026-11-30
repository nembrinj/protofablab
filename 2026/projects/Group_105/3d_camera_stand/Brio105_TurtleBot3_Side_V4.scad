// Brio 105 / TurtleBot3 Burger: two-piece low side mount, millimeters.
// Coordinates in assembly: second deck top z=0, edge x=0, outward +x.
// Set part="anchor", "holder", or "assembly". Holder STL is laid on its outer face.
$fn=48;
part="assembly";
module capsule(a,b,d,z,h){hull() for(p=[a,b]) translate([p[0],p[1],z]) cylinder(d=d,h=h);}
module rounded_plate(x0,x1,y0,y1,r,z,h){hull() for(x=[x0+r,x1-r],y=[y0+r,y1-r]) translate([x,y,z]) cylinder(r=r,h=h);}
module anchor(){difference(){
 rounded_plate(-38,28,-44,44,3,0,6);
 // Chassis slots; select at least two, ideally four spread out.
 for(y=[-32,-16,0,16,32]) capsule([-30,y],[-8,y],3.8,-1,8);
 // Matching holder attachment holes, outside deck.
 for(x=[10,21],y=[-29,29]) translate([x,y,-1]) cylinder(d=3.6,h=8);
}}
module rib(y){ // polygon in XZ, extruded along Y
 translate([0,y,0]) rotate([90,0,0]) linear_extrude(height=6)
 polygon([[4,-5],[27,-5],[51,-24],[51,-49],[45,-49],[4,-6]]);
}
module holder(){difference(){union(){
 rounded_plate(4,28,-44,44,2,-6,6);
 // 6-mm monitor-style rail, 88 mm wide, top edge 24 mm below deck.
 translate([45,-44,-49]) cube([6,88,25]);
 // Outer gussets leave 76 mm clear for camera clip between them.
 rib(44);rib(-38);
 }
 for(x=[10,21],y=[-29,29]) translate([x,y,-7]) cylinder(d=3.6,h=8);
 // Tie holes through vertical rail; use a strap around camera clip if practical.
 for(y=[-34,34]) translate([44,y,-41]) rotate([0,90,0]) cylinder(d=4.5,h=8);
}}
if(part=="anchor") anchor();
else if(part=="holder") translate([49,0,51]) rotate([0,90,0]) holder();
else {color("steelblue") anchor();color("orange") holder();}
