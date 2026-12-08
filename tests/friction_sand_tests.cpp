#include "SandboxScene.h"
#include "PhysicsToolbox.h"
#include "Collisions.h"
#include <cmath>
#include <iostream>
#include <stdexcept>

void check(bool ok, const char* label)
{
    std::cout << (ok ? "PASS " : "FAIL ") << label << '\n';
    if (!ok) throw std::runtime_error(label);
}
int main()
{
    PhysicsToolbox physics;
    auto ball = Shapes::createCircle({0,-8.51},0.5,1.0);
    ball.velocity = {4,-1};
    ball.restitution = 0;
    auto smooth = ball, rough = ball;
    SandboxScene::applyWalls(smooth,0);
    SandboxScene::applyWalls(rough,1);
    check(std::abs(smooth.velocity.x-4)<1e-10,"zero floor friction preserves horizontal velocity");
    check(rough.velocity.x<4 && rough.angularVelocity<0,"floor friction reduces slip and induces spin");
    check(physics.kineticEnergy(rough)<physics.kineticEnergy(smooth),"floor friction dissipates kinetic energy");
    auto side = Shapes::createCircle({15.51,0},0.5,1);
    side.velocity={1,4};
    SandboxScene::applyWalls(side,1);
    check(std::abs(side.velocity.y-4)<1e-10,"side walls remain frictionless");
    auto a=Shapes::createCircle({0,0},0.5,1), b=Shapes::createCircle({0.99,0},0.5,1);
    a.velocity={2,3}; b.velocity={0,0};
    a.restitution=b.restitution=0;
    auto m=Collisions::detect(a,b);
    auto c=a,d=b;
    Collisions::resolve(c,d,m);
    check(std::abs(c.velocity.y-3)<1e-10,"ordinary body collisions remain frictionless");
    a.sand=b.sand=true;
    double before=physics.kineticEnergy(a)+physics.kineticEnergy(b);
    Vec2 p=a.velocity*a.mass+b.velocity*b.mass;
    Collisions::resolve(a,b,m);
    check(a.velocity.y<3 && b.velocity.y>0,"grain contact transfers tangential momentum");
    check((a.velocity*a.mass+b.velocity*b.mass-p).length()<1e-10,"grain contact conserves linear momentum");
    check(physics.kineticEnergy(a)+physics.kineticEnergy(b)<before,"grain contact dissipates kinetic energy");
    std::vector<Shapes> grains;
    check(SandboxScene::spawnSand(grains,{0,0},150,0.08,0.5)==150,"sand pour creates requested grains in empty space");
    bool valid=true;
    for (std::size_t i=0;i<grains.size();++i) {
        valid &= grains[i].sand && grains[i].mass>0 && SandboxScene::fits(grains[i]);
        for (std::size_t j=0;j<i;++j) valid &= !Collisions::detect(grains[i],grains[j]).collided;
    }
    check(valid,"grains are valid and initially nonoverlapping");
    physics.setThreadCount(4);
    for(int i=0;i<600;++i){physics.step(grains);for(auto& g:grains) SandboxScene::applyWalls(g,0.6);}
    valid=true;
    for(auto& g:grains) valid &= std::isfinite(g.position.x)&&std::isfinite(g.position.y)&&std::isfinite(g.velocity.x)&&std::isfinite(g.velocity.y)&&g.position.y>=-SandboxScene::halfHeight+g.radius-1e-9;
    check(valid,"150 grains remain finite and above floor after five seconds");
}
