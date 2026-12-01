#include <SFML/Graphics.hpp>
#include <iostream>

struct CircleBody {
  sf::Vector2f startPos;
  sf::Vector2f pos;
  sf::Vector2f vel;
  float radius;
  float mass;
  float restitution;
  bool isFast;
  sf::Color color;
};

struct Wall {
  sf::Vector2f a;
  sf::Vector2f b;
};

struct Contact {
  bool hasCollision = false;
  sf::Vector2f normal;
  float penetration = 0.0f;
};

// математика
float dot(sf::Vector2f a, sf::Vector2f b) { return a.x * b.x + a.y * b.y; }

float lengthSq(sf::Vector2f v) { return v.x * v.x + v.y * v.y; }

// столкновения
Contact detectCircleCircle(const CircleBody& a, const CircleBody& b) {
  Contact res;
  sf::Vector2f diff = b.pos - a.pos;
  float distSq = lengthSq(diff);
  float radiusSum = a.radius + b.radius;

  if (distSq > radiusSum * radiusSum) return res;

  float dist = std::sqrt(distSq);
  res.hasCollision = true;
  res.normal = (dist > 0.0001f) ? (diff / dist) : sf::Vector2f(1.f, 0.f);
  res.penetration = radiusSum - dist;
  return res;
}

Contact detectCircleWall(const CircleBody& c, const Wall& w) {
  Contact res;
  sf::Vector2f ab = w.b - w.a;
  sf::Vector2f ac = c.pos - w.a;

  float abLenSq = lengthSq(ab);
  float t = (abLenSq > 0.0001f) ? (dot(ac, ab) / abLenSq) : 0.0f;
  t = std::max(0.0f, std::min(1.0f, t));

  sf::Vector2f closest = w.a + ab * t;
  sf::Vector2f diff = c.pos - closest;
  float distSq = lengthSq(diff);

  if (distSq > c.radius * c.radius) return res;

  float dist = std::sqrt(distSq);
  res.hasCollision = true;
  res.normal = (dist > 0.0001f) ? (diff / dist) : sf::Vector2f(0.f, -1.f);
  res.penetration = c.radius - dist;
  return res;
}

void resolveCircleWall(CircleBody& c, const Contact& contact) {
  if (!contact.hasCollision) return;

  const float slop = 0.05f;
  const float percent = 0.8f;
  if (contact.penetration > slop) {
    c.pos += contact.normal * ((contact.penetration - slop) * percent);
  }

  float velAlongNormal = dot(c.vel, contact.normal);
  if (velAlongNormal > 0) return;

  float e = (std::abs(velAlongNormal) < 15.0f) ? 0.0f : c.restitution;
  c.vel -= contact.normal * ((1.0f + e) * velAlongNormal);
}

void resolveCircleCircle(CircleBody& a, CircleBody& b, const Contact& contact) {
  if (!contact.hasCollision) return;

  const float slop = 0.05f;
  const float percent = 0.8f;
  float totalMass = a.mass + b.mass;

  if (contact.penetration > slop && totalMass > 0.0f) {
    sf::Vector2f correction =
        contact.normal * (((contact.penetration - slop) / totalMass) * percent);
    a.pos -= correction * b.mass;
    b.pos += correction * a.mass;
  }

  sf::Vector2f relVel = b.vel - a.vel;
  float velAlongNormal = dot(relVel, contact.normal);
  if (velAlongNormal > 0) return;

  float e = std::min(a.restitution, b.restitution);
  if (std::abs(velAlongNormal) < 15.0f) e = 0.0f;

  float impulse = -(1.0f + e) * velAlongNormal / totalMass;
  a.vel -= contact.normal * (impulse * b.mass);
  b.vel += contact.normal * (impulse * a.mass);
}

// дискретный
void stepDiscrete(std::vector<CircleBody>& bodies,
                  const std::vector<Wall>& walls, float dt) {
  for (auto& b : bodies) {
    b.pos += b.vel * dt;
  }

  for (size_t i = 0; i < bodies.size(); ++i) {
    for (const auto& w : walls) {
      Contact c = detectCircleWall(bodies[i], w);
      if (c.hasCollision) resolveCircleWall(bodies[i], c);
    }
  }

  for (size_t i = 0; i < bodies.size(); ++i) {
    for (size_t j = i + 1; j < bodies.size(); ++j) {
      Contact c = detectCircleCircle(bodies[i], bodies[j]);
      if (c.hasCollision) resolveCircleCircle(bodies[i], bodies[j], c);
    }
  }
}

// multi-rate
void stepMultiRate(std::vector<CircleBody>& bodies,
                   const std::vector<Wall>& walls, float dt) {
  const int SUB_STEPS = 4;
  const float subDt = dt / static_cast<float>(SUB_STEPS);

  std::vector<bool> active240Hz(bodies.size(), false);
  for (size_t i = 0; i < bodies.size(); ++i) {
    bodies[i].startPos = bodies[i].pos;
    active240Hz[i] = bodies[i].isFast;
  }

  for (int s = 0; s < SUB_STEPS; ++s) {
    for (size_t i = 0; i < bodies.size(); ++i) {
      if (active240Hz[i]) bodies[i].pos += bodies[i].vel * subDt;
    }

    for (size_t i = 0; i < bodies.size(); ++i) {
      if (!active240Hz[i]) continue;

      for (const auto& w : walls) {
        Contact c = detectCircleWall(bodies[i], w);
        if (c.hasCollision) resolveCircleWall(bodies[i], c);
      }

      for (size_t j = 0; j < bodies.size(); ++j) {
        if (i == j) continue;

        if (active240Hz[j]) {
          if (i < j) {
            Contact c = detectCircleCircle(bodies[i], bodies[j]);
            if (c.hasCollision) resolveCircleCircle(bodies[i], bodies[j], c);
          }
        } else {
          float elapsed = (s + 1) * subDt;
          sf::Vector2f savedPos = bodies[j].pos;
          bodies[j].pos = bodies[j].startPos + bodies[j].vel * elapsed;

          Contact c = detectCircleCircle(bodies[i], bodies[j]);
          if (c.hasCollision) {
            resolveCircleCircle(bodies[i], bodies[j], c);
            active240Hz[j] = true;
          } else {
            bodies[j].pos = savedPos;
          }
        }
      }
    }
  }

  for (size_t i = 0; i < bodies.size(); ++i) {
    if (!active240Hz[i]) bodies[i].pos += bodies[i].vel * dt;
  }

  for (size_t i = 0; i < bodies.size(); ++i) {
    for (const auto& w : walls) {
      Contact c = detectCircleWall(bodies[i], w);
      if (c.hasCollision) resolveCircleWall(bodies[i], c);
    }
  }

  for (size_t i = 0; i < bodies.size(); ++i) {
    for (size_t j = i + 1; j < bodies.size(); ++j) {
      Contact c = detectCircleCircle(bodies[i], bodies[j]);
      if (c.hasCollision) resolveCircleCircle(bodies[i], bodies[j], c);
    }
  }
}

// CCD
struct TOIEvent {
  float toi = 1e9f;
  int type = 0;
  size_t indexA = 0;
  size_t indexB = 0;
  sf::Vector2f normal;
};

float sweepCircleWall(const CircleBody& c, const Wall& w, float maxDt,
                      sf::Vector2f& outNormal) {
  sf::Vector2f ab = w.b - w.a;
  float abLenSq = lengthSq(ab);
  if (abLenSq < 0.0001f) return -1.0f;

  float abLen = std::sqrt(abLenSq);
  sf::Vector2f wallDir = ab / abLen;
  sf::Vector2f wallNorm(-wallDir.y, wallDir.x);

  if (dot(c.pos - w.a, wallNorm) < 0.0f) {
    wallNorm = -wallNorm;
  }

  float bestT = maxDt + 1.0f;
  bool hit = false;

  float velAlongNorm = dot(c.vel, wallNorm);
  if (velAlongNorm < -0.0001f) {
    float distToLine = dot(c.pos - w.a, wallNorm);
    float t = (distToLine - c.radius) / (-velAlongNorm);

    if (t >= 0.0f && t <= maxDt) {
      sf::Vector2f hitPos = c.pos + c.vel * t;
      float proj = dot(hitPos - w.a, wallDir);
      if (proj >= 0.0f && proj <= abLen) {
        bestT = t;
        outNormal = wallNorm;
        hit = true;
      }
    }
  }

  sf::Vector2f endpoints[2] = {w.a, w.b};
  for (int k = 0; k < 2; ++k) {
    sf::Vector2f dp = c.pos - endpoints[k];
    float a = lengthSq(c.vel);
    if (a < 0.0001f) continue;

    float b = 2.0f * dot(dp, c.vel);
    float cCoef = lengthSq(dp) - c.radius * c.radius;
    float disc = b * b - 4.0f * a * cCoef;

    if (disc >= 0.0f) {
      float t = (-b - std::sqrt(disc)) / (2.0f * a);
      if (t >= 0.0f && t <= maxDt && t < bestT) {
        bestT = t;
        sf::Vector2f hitPos = c.pos + c.vel * t;
        sf::Vector2f diff = hitPos - endpoints[k];
        float d = std::sqrt(lengthSq(diff));
        outNormal = (d > 0.0001f) ? (diff / d) : wallNorm;
        hit = true;
      }
    }
  }

  return hit ? bestT : -1.0f;
}

float sweepCircleCircle(const CircleBody& a, const CircleBody& b, float maxDt,
                        sf::Vector2f& outNormal) {
  sf::Vector2f dp = b.pos - a.pos;
  sf::Vector2f dv = b.vel - a.vel;
  float rSum = a.radius + b.radius;

  float cCoef = lengthSq(dp) - rSum * rSum;
  if (cCoef <= 0.0f) return -1.0f;

  float bCoef = dot(dp, dv);
  if (bCoef >= 0.0f) return -1.0f;

  float aCoef = lengthSq(dv);
  if (aCoef < 0.0001f) return -1.0f;

  float disc = bCoef * bCoef - aCoef * cCoef;
  if (disc < 0.0f) return -1.0f;

  float t = (-bCoef - std::sqrt(disc)) / aCoef;
  if (t >= 0.0f && t <= maxDt) {
    sf::Vector2f posA = a.pos + a.vel * t;
    sf::Vector2f posB = b.pos + b.vel * t;
    sf::Vector2f diff = posB - posA;
    float d = std::sqrt(lengthSq(diff));
    outNormal = (d > 0.0001f) ? (diff / d) : sf::Vector2f(1.f, 0.f);
    return t;
  }

  return -1.0f;
}

void stepCCD(std::vector<CircleBody>& bodies, const std::vector<Wall>& walls,
             float dt) {
  float remainingDt = dt;
  const int MAX_SUB_EVENTS = 16;

  for (int iter = 0; iter < MAX_SUB_EVENTS && remainingDt > 0.00001f; ++iter) {
    TOIEvent earliest;
    earliest.toi = remainingDt;

    for (size_t i = 0; i < bodies.size(); ++i) {
      for (size_t w = 0; w < walls.size(); ++w) {
        sf::Vector2f norm;
        float t = sweepCircleWall(bodies[i], walls[w], earliest.toi, norm);
        if (t >= 0.0f && t < earliest.toi) {
          earliest.toi = t;
          earliest.type = 1;
          earliest.indexA = i;
          earliest.normal = norm;
        }
      }
    }

    for (size_t i = 0; i < bodies.size(); ++i) {
      for (size_t j = i + 1; j < bodies.size(); ++j) {
        sf::Vector2f norm;
        float t = sweepCircleCircle(bodies[i], bodies[j], earliest.toi, norm);
        if (t >= 0.0f && t < earliest.toi) {
          earliest.toi = t;
          earliest.type = 2;
          earliest.indexA = i;
          earliest.indexB = j;
          earliest.normal = norm;
        }
      }
    }

    for (auto& b : bodies) {
      b.pos += b.vel * earliest.toi;
    }

    if (earliest.type == 1) {
      Contact c;
      c.hasCollision = true;
      c.normal = earliest.normal;
      c.penetration = 0.0f;
      resolveCircleWall(bodies[earliest.indexA], c);
    } else if (earliest.type == 2) {
      Contact c;
      c.hasCollision = true;
      c.normal = earliest.normal;
      c.penetration = 0.0f;
      resolveCircleCircle(bodies[earliest.indexA], bodies[earliest.indexB], c);
    }

    remainingDt -= earliest.toi;
  }

  for (size_t i = 0; i < bodies.size(); ++i) {
    for (const auto& w : walls) {
      Contact c = detectCircleWall(bodies[i], w);
      if (c.hasCollision) resolveCircleWall(bodies[i], c);
    }
  }
  for (size_t i = 0; i < bodies.size(); ++i) {
    for (size_t j = i + 1; j < bodies.size(); ++j) {
      Contact c = detectCircleCircle(bodies[i], bodies[j]);
      if (c.hasCollision) resolveCircleCircle(bodies[i], bodies[j], c);
    }
  }
}

// Инициализация
void initTunnelingScene(std::vector<CircleBody>& bodies,
                        std::vector<Wall>& walls) {
  bodies = {{{150.f, 350.f},
             {150.f, 350.f},
             {2200.f, 150.f},
             8.f,
             1.f,
             1.0f,
             true,
             sf::Color(255, 70, 70)}};

  walls = {{{50.f, 50.f}, {950.f, 50.f}},
           {{950.f, 50.f}, {950.f, 650.f}},
           {{950.f, 650.f}, {50.f, 650.f}},
           {{50.f, 650.f}, {50.f, 50.f}},
           {{500.f, 100.f}, {500.f, 600.f}}};
}

void initMultiRateScene(std::vector<CircleBody>& bodies,
                        std::vector<Wall>& walls) {
  bodies.clear();

  for (int i = 0; i < 10; ++i) {
    float x = 140.f + (i % 5) * 160.f;
    float y = (i < 5) ? 200.f : 500.f;
    float vx = (i % 2 == 0) ? 110.f : -95.f;
    float vy = (i % 3 == 0) ? 85.f : -105.f;
    float r = (i % 2 == 0) ? 18.f : 24.f;
    bodies.push_back({{x, y},
                      {x, y},
                      {vx, vy},
                      r,
                      6.f,
                      0.95f,
                      false,
                      sf::Color(80, 160, 255)});
  }

  bodies.push_back({{100.f, 350.f},
                    {100.f, 350.f},
                    {1600.f, 120.f},
                    8.f,
                    1.f,
                    0.95f,
                    true,
                    sf::Color(255, 70, 70)});
  bodies.push_back({{900.f, 300.f},
                    {900.f, 300.f},
                    {-1500.f, -180.f},
                    8.f,
                    1.f,
                    0.95f,
                    true,
                    sf::Color(255, 130, 60)});

  walls = {{{40.f, 40.f}, {960.f, 40.f}},    {{960.f, 40.f}, {960.f, 660.f}},
           {{960.f, 660.f}, {40.f, 660.f}},  {{40.f, 660.f}, {40.f, 40.f}},
           {{320.f, 100.f}, {320.f, 450.f}}, {{500.f, 250.f}, {500.f, 600.f}},
           {{680.f, 100.f}, {680.f, 450.f}}};
}

int main() {
  sf::RenderWindow window(sf::VideoMode(1000, 700),
                          "Part 1: Discrete(60Hz - Tunneling)");
  window.setFramerateLimit(60);

  std::vector<CircleBody> bodies;
  std::vector<Wall> walls;

  const float dt = 1.0f / 60.0f;
  float elapsedTime = 0.0f;
  int stage = 0;

  while (window.isOpen()) {
    sf::Event event;
    while (window.pollEvent(event)) {
      if (event.type == sf::Event::Closed) window.close();
    }

    elapsedTime += dt;

    if (elapsedTime < 24.0f and elapsedTime > 16.0f) {
      if (stage != 1) {
        initTunnelingScene(bodies, walls);
        window.setTitle("1. Discrete (60Hz) - Tunneling");
        stage = 1;
      }
      stepDiscrete(bodies, walls, dt);
    } else if (elapsedTime < 32.0f and elapsedTime > 16.0f) {
      if (stage != 2) {
        initTunnelingScene(bodies, walls);
        window.setTitle("2. CCD - Continuous Collision Detection");
        stage = 2;
      }
      stepCCD(bodies, walls, dt);
    } else if (elapsedTime > 16.0f) {
      if (stage != 3) {
        initMultiRateScene(bodies, walls);
        window.setTitle("3. Multi-rate (60Hz + 240Hz Sync)");
        stage = 3;
      }
      stepMultiRate(bodies, walls, dt);
    }

    elapsedTime += dt;

    window.clear(sf::Color(25, 25, 30));

    sf::VertexArray lines(sf::Lines, walls.size() * 2);
    for (size_t i = 0; i < walls.size(); ++i) {
      lines[i * 2].position = walls[i].a;
      lines[i * 2 + 1].position = walls[i].b;
    }
    window.draw(lines);

    sf::CircleShape shape;
    for (const auto& b : bodies) {
      shape.setRadius(b.radius);
      shape.setOrigin(b.radius, b.radius);
      shape.setPosition(b.pos);
      shape.setFillColor(b.color);
      window.draw(shape);
    }

    window.display();
  }

  return 0;
}
