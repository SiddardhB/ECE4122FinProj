#include "PhysicsToolbox.h"
#include "Collisions.h"
#include "SandboxScene.h"
#include <set>
#include <algorithm>
#include <iostream>
#include <iomanip>
#include <random>
#include <stdexcept>

int failures = 0;
void check(bool pass, const char* label)
{
    std::cout << (pass ? "PASS " : "FAIL ") << label << '\n';
    if (!pass) ++failures;
}
bool near(double a,double b,double tol=1e-9) { return std::abs(a-b) <= tol; }

void collisionTest(Shapes a, Shapes b, int expectedContacts, const char* label, bool expectSpin=false)
{
    PhysicsToolbox physics;
    physics.setGravity({0,0});
    double e0 = physics.kineticEnergy(a)+physics.kineticEnergy(b);
    Vec2 p0 = a.velocity*a.mass+b.velocity*b.mass;
    auto angular = [](const Shapes& o) { return o.position.cross(o.velocity*o.mass)+o.momentOfInertia*o.angularVelocity; };
    double l0 = angular(a)+angular(b);
    auto m = Collisions::detect(a,b);
    Collisions::resolve(a,b,m);
    double e1 = physics.kineticEnergy(a)+physics.kineticEnergy(b);
    Vec2 p1 = a.velocity*a.mass+b.velocity*b.mass;
    double l1 = angular(a)+angular(b);
    double ee = std::abs(e1-e0)/e0*100;
    double pe = (p1-p0).length()/std::max(p0.length(),1e-12)*100;
    std::cout << label << ": E error=" << ee << "%, P error=" << pe << "%\n";
    check(m.collided && m.contactCount==expectedContacts && ee<0.1 && pe<0.1 && near(l0,l1,1e-8)
        && (expectSpin ? std::abs(b.angularVelocity)>1e-6 : near(a.angularVelocity,0)&&near(b.angularVelocity,0)),label);
}

int main()
{
    std::cout << std::scientific << std::setprecision(3);
    PhysicsToolbox p;
    std::vector<Shapes> objects{Shapes::createCircle({0,0},0.5,1)};
    objects[0].velocity={10,10};
    double e0=p.totalEnergy(objects), maxError=0;
    for (int i=1;i<=240;++i)
    {
        p.step(objects);
        double t=i*PhysicsToolbox::timeStep;
        Vec2 exact(10*t,10*t-4.905*t*t);
        maxError=std::max(maxError,(objects[0].position-exact).length()/exact.length()*100);
    }
    std::cout << "Projectile max position error=" << maxError << "%\n";
    check(maxError<1 && near(e0,p.totalEnergy(objects),1e-8),"projectile and mechanical energy");
    Shapes a=Shapes::createCircle({0,0},1,1), b=Shapes::createCircle({1.9,0},1,2);
    a.velocity={5,0};
    collisionTest(a,b,1,"unequal mass circles");
    auto m=Collisions::detect(a,b); Collisions::resolve(a,b,m);
    check(near(a.velocity.x,-5.0/3)&&near(b.velocity.x,10.0/3),"analytical collision velocities");
    a=Shapes::createCircle({0,0},1,1); b=Shapes::createCircle({1.5,1},1,2); a.velocity={5,0};
    collisionTest(a,b,1,"oblique circles");
    a=Shapes::createCircle({-1.4,0.6},0.5,1); a.velocity={5,0};
    b=Shapes::createRectangle({0,0},2,2,2);
    collisionTest(a,b,1,"off-center circle/rectangle",true);
    auto forward=Collisions::detect(a,b), reverse=Collisions::detect(b,a);
    check(forward.collided&&reverse.collided&&near((forward.normal+reverse.normal).length(),0),"reversed shape order");
    a.position={-1.4,0}; collisionTest(a,b,1,"centered circle/rectangle");
    a.position={-1.3,1.3}; check(Collisions::detect(a,b).collided,"circle corner contact");
    a.position={-1.4,1.4}; check(!Collisions::detect(a,b).collided,"circle corner miss");
    a.position={0,0}; check(near(Collisions::detect(a,b).penetration,1.5),"contained circle");
    a=Shapes::createRectangle({-1.9,0},2,2,1); a.velocity={5,0};
    collisionTest(a,b,2,"flat rectangle/rectangle");
    b.rotation=0.35; a.position={-2.1,0.25};
    auto rotated=Collisions::detect(a,b);
    check(rotated.collided&&rotated.contactCount>=1&&rotated.contactCount<=2,"rotated rectangles");
    a.position={-5,0}; check(!Collisions::detect(a,b).collided,"separated rectangles");
    auto triangle=Shapes::createPolygon({0,0},{{0,0},{2,0},{0,2}},3);
    check(near(triangle.momentOfInertia,4.0/3),"triangle centroidal inertia");
    triangle.setMass(6); check(near(triangle.momentOfInertia,8.0/3),"mass update inertia");
    a=Shapes::createCircle({0,0},1,1); a.velocity={5,0}; b=Shapes::createCircle({1.9,0},1,0);
    m=Collisions::detect(a,b); Collisions::resolve(a,b,m); Collisions::correctPenetration(a,b,m);
    check(near(a.velocity.x,-5)&&near(b.position.x,1.9)&&near(b.velocity.length(),0),"static body");
    a=Shapes::createCircle({0,0},1,1); b=Shapes::createCircle({1.9,0},1,1); a.velocity={5,0}; a.restitution=0;
    m=Collisions::detect(a,b); Collisions::resolve(a,b,m);
    check(near(a.velocity.x,2.5)&&near(b.velocity.x,2.5),"inelastic collision");
    std::mt19937 rng(7); std::uniform_real_distribution<double> pos(-10,10);
    objects.clear();
    for (int i=0;i<400;++i)
    {
        auto o=i%2 ? Shapes::createCircle({pos(rng),pos(rng)},0.4,1) : Shapes::createRectangle({pos(rng),pos(rng)},1,0.5,1);
        o.rotation=pos(rng); objects.push_back(o);
    }
    // A long static floor must not inflate every grid cell or be missed.
    objects.push_back(Shapes::createRectangle({0,-8},24,1,0));
    objects.insert(objects.begin(),Shapes::createRectangle({0,8},24,1,0));
    SpatialGrid grid; grid.build(objects);
    bool complete=true;
    for (size_t i=0;i<objects.size();++i)
    {
        std::set<size_t> found;
        grid.visit(i,[&](size_t j){ if(j<=i || !found.insert(j).second) complete=false; });
        for(size_t j=i+1;j<objects.size();++j)
            if (Collisions::detect(objects[i],objects[j]).collided && !found.count(j)) complete=false;
    }
    check(complete,"mixed spatial grid versus brute force, oversized static bodies");
    auto initial=objects; p.setGravity({0,0}); p.setThreadCount(1);
    for(int i=0;i<30;++i) p.step(objects);
    for(int n : {2,4,8})
    {
        auto parallel=initial; p.setThreadCount(n);
        for(int i=0;i<30;++i) p.step(parallel);
        bool same=true;
        for(size_t i=0;i<objects.size();++i)
            same &= objects[i].position.x==parallel[i].position.x && objects[i].position.y==parallel[i].position.y &&
                    objects[i].velocity.x==parallel[i].velocity.x && objects[i].velocity.y==parallel[i].velocity.y &&
                    objects[i].rotation==parallel[i].rotation && objects[i].angularVelocity==parallel[i].angularVelocity;
        check(same,n==2?"mixed serial/2-thread agreement":n==4?"mixed serial/4-thread agreement":"mixed serial/8-thread agreement");
    }
    p.setThreadCount(1);
    objects = {Shapes::createCircle({-2,0},0.5,1), Shapes::createCircle({2,0},0.5,1)};
    objects[0].velocity = {2,0}; objects[1].velocity = {-2,0};
    double collisionEnergy = p.totalEnergy(objects);
    for (int i=0;i<120;++i) p.step(objects);
    check(near(objects[0].velocity.x,-2)&&near(objects[1].velocity.x,2)&&near(p.totalEnergy(objects),collisionEnergy),"end-to-end collision during stepping");
    objects = {Shapes::createCircle({0,2},0.5,1), Shapes::createRectangle({0,0},10,1,0)};
    p.setGravity({0,-9.81});
    bool bounced=false;
    for (int i=0;i<120;++i) { p.step(objects); if (objects[0].velocity.y>0) bounced=true; }
    check(bounced&&objects[0].position.y>=0.99&&near(objects[1].position.y,0),"gravity and rectangular floor bounce");
    using namespace SandboxScene;
    a=Shapes::createRectangle({0,-8.1},2,2,1); a.velocity={0,-5};
    applyWalls(a);
    check(near(a.velocity.y,5)&&near(a.angularVelocity,0)&&near(a.position.y,-8),"flat polygon wall bounce");
    a=Shapes::createRectangle({15.7,0},2,1,1); a.rotation=0.4; a.velocity={5,0};
    double wallEnergy=p.kineticEnergy(a);
    applyWalls(a);
    check(std::abs(a.angularVelocity)>1e-6 && near(p.kineticEnergy(a),wallEnergy) && a.position.x<15.7,"rotated polygon wall bounce conserves kinetic energy");
    a=Shapes::createCircle({0,-8.8},0.5,1); a.velocity={0,-3}; applyWalls(a);
    check(near(a.velocity.y,3)&&near(a.position.y,-8.5),"circle wall bounce");
    a=Shapes::createRectangle({0,0},2,1,1); a.rotation=0.6;
    objects={a,Shapes::createCircle({3,0},0.5,1)};
    check(pick(objects,{0,0})==0 && pick(objects,{3,0})==1 && pick(objects,{5,0})==objects.size(),"point picking for polygons and circles");
    b=Shapes::createCircle({0,0},0.5,1);
    check(!canPlace(b,objects)&&canPlace(b,objects,0)&&!canPlace(Shapes::createCircle({16,0},1,1),objects),"placement rejects overlaps and out of bounds");
    populateStressScene(objects,50000);
    bool valid=objects.size()==50000;
    for (const auto& o:objects) valid &= fits(o);
    grid.build(objects);
    for(size_t i=0;i<objects.size();++i) grid.visit(i,[&](size_t j){ if(Collisions::detect(objects[i],objects[j]).collided) valid=false; });
    check(valid,"50,000-body stress scene is in bounds and nonoverlapping");
    return failures ? 1 : 0;
}
