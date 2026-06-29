#include <GL/glut.h>
#include <iostream>
#include <vector>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <string>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Parámetros Globales (Idénticos al original)
int WINDOW_WIDTH = 1100; // 800 de simulación + 300 para el panel de texto
int WINDOW_HEIGHT = 600;
int SIM_WIDTH = 800;     // El ancho original de tu área de boids
int NUM_BOIDS = 50;
float PERCEPTION_RADIUS = 50.0f;
float SEPARATION_WEIGHT = 1.5f;
float ALIGNMENT_WEIGHT = 1.0f;
float COHESION_WEIGHT = 1.0f;
float MAX_SPEED = 4.0f;
float MIN_SPEED = 1.0f;
float MAX_FORCE = 0.1f;

// 1. Estructura Matemática Auxiliar
struct Vec2 {
    float x, y;
    Vec2(float x = 0, float y = 0) : x(x), y(y) {}
    
    Vec2 operator+(const Vec2& v) const { return Vec2(x + v.x, y + v.y); }
    Vec2 operator-(const Vec2& v) const { return Vec2(x - v.x, y - v.y); }
    Vec2 operator*(float s) const { return Vec2(x * s, y * s); }
    Vec2 operator/(float s) const { return Vec2(x / s, y / s); }
    Vec2& operator+=(const Vec2& v) { x += v.x; y += v.y; return *this; }
    
    float mag() const { return std::sqrt(x * x + y * y); }
    
    void normalize() {
        float m = mag();
        if (m > 0) { x /= m; y /= m; }
    }
    
    void limit(float max) {
        if (mag() > max) {
            normalize();
            x *= max; y *= max;
        }
    }

    float distance(const Vec2& v) const {
        float dx = x - v.x;
        float dy = y - v.y;
        return std::sqrt(dx * dx + dy * dy);
    }
};

// 1. Estructura del Boid
struct Boid {
    Vec2 position;
    Vec2 velocity;
    Vec2 acceleration;

    Boid(float startX, float startY) {
        position = Vec2(startX, startY);
        float angle = (rand() % 360) * M_PI / 180.0f;
        velocity = Vec2(std::cos(angle), std::sin(angle)) * MAX_SPEED;
        acceleration = Vec2(0, 0);
    }

    // 4. Reglas
    void applyBehaviors(const std::vector<Boid>& boids) {
        Vec2 separation(0, 0);
        Vec2 alignment(0, 0);
        Vec2 cohesion(0, 0);
        int total = 0;

        for (const auto& other : boids) {
            float d = position.distance(other.position);
            if (d > 0 && d < PERCEPTION_RADIUS) {
                Vec2 diff = position - other.position;
                diff.normalize();
                diff = diff / d; 
                separation += diff;
                alignment += other.velocity;
                cohesion += other.position;
                total++;
            }
        }

        if (total > 0) {
            separation = separation / (float)total;
            alignment = alignment / (float)total;
            cohesion = cohesion / (float)total;

            if (separation.mag() > 0) {
                separation.normalize();
                separation = separation * MAX_SPEED - velocity;
                separation.limit(MAX_FORCE);
            }

            alignment.normalize();
            alignment = alignment * MAX_SPEED - velocity;
            alignment.limit(MAX_FORCE);

            cohesion = cohesion - position;
            cohesion.normalize();
            cohesion = cohesion * MAX_SPEED - velocity;
            cohesion.limit(MAX_FORCE);
        }

        // 5. Combinación
        acceleration += separation * SEPARATION_WEIGHT;
        acceleration += alignment * ALIGNMENT_WEIGHT;
        acceleration += cohesion * COHESION_WEIGHT;
    }

    // 6. Actualización y Límites
    void update() {
        velocity += acceleration;
        float speed = velocity.mag();
        if (speed > MAX_SPEED) {
            velocity.normalize();
            velocity = velocity * MAX_SPEED;
        } else if (speed < MIN_SPEED && speed > 0) {
            velocity.normalize();
            velocity = velocity * MIN_SPEED;
        }

        position += velocity;
        acceleration = Vec2(0, 0);
        edges();
    }

    // 7. Mundo Toroidal limitado al área de simulación original (SIM_WIDTH)
    void edges() {
        if (position.x > SIM_WIDTH) position.x = 0;
        if (position.x < 0) position.x = SIM_WIDTH;
        if (position.y > WINDOW_HEIGHT) position.y = 0;
        if (position.y < 0) position.y = WINDOW_HEIGHT;
    }

    // 3. Representación
    void draw() const {
        glPushMatrix();
        glTranslatef(position.x, position.y, 0);
        float angle = std::atan2(velocity.y, velocity.x) * 180.0f / M_PI;
        glRotatef(angle, 0, 0, 1);
        
        glBegin(GL_TRIANGLES);
        glColor3f(0.2f, 0.8f, 0.8f);
        glVertex2f(10.0f, 0.0f);   
        glVertex2f(-6.0f, 5.0f);   
        glVertex2f(-6.0f, -5.0f);  
        glEnd();
        
        glPopMatrix();
    }
};

std::vector<Boid> flock;

// 2. Inicialización adaptada al espacio de simulación
void initBoids(int count) {
    flock.clear();
    for (int i = 0; i < count; i++) {
        flock.push_back(Boid(rand() % SIM_WIDTH, rand() % WINDOW_HEIGHT));
    }
}

// Función auxiliar simple para renderizar texto en OpenGL
void renderText(float x, float y, const std::string& text) {
    glColor3f(1.0f, 1.0f, 1.0f);
    glRasterPos2f(x, y);
    for (char c : text) {
        glutBitmapCharacter(GLUT_BITMAP_HELVETICA_12, c);
    }
}

// Bucle de renderizado de GLUT
void display() {
    glClear(GL_COLOR_BUFFER_BIT);
    
    // 1. Render de Boids
    for (auto& boid : flock) {
        boid.applyBehaviors(flock);
        boid.update();
        boid.draw();
    }
    
    // 2. Fondo del panel lateral derecho (Gris oscuro)
    glColor3f(0.13f, 0.13f, 0.16f);
    glBegin(GL_QUADS);
    glVertex2f(SIM_WIDTH, 0);
    glVertex2f(WINDOW_WIDTH, 0);
    glVertex2f(WINDOW_WIDTH, WINDOW_HEIGHT);
    glVertex2f(SIM_WIDTH, WINDOW_HEIGHT);
    glEnd();
    
    // Línea divisoria vertical
    glColor3f(0.3f, 0.3f, 0.35f);
    glBegin(GL_LINES);
    glVertex2f(SIM_WIDTH, 0);
    glVertex2f(SIM_WIDTH, WINDOW_HEIGHT);
    glEnd();

    // 3. Panel de Texto Informativo
    float uiX = SIM_WIDTH + 20;
    char buffer[50];

    renderText(uiX, 40, "--- CONTROLES DE SIMULACION ---");

    snprintf(buffer, sizeof(buffer), "Separacion: %.1f    [ Q (+) / A (-) ]", SEPARATION_WEIGHT);
    renderText(uiX, 90, buffer);

    snprintf(buffer, sizeof(buffer), "Alineamiento: %.1f  [ W (+) / S (-) ]", ALIGNMENT_WEIGHT);
    renderText(uiX, 130, buffer);

    snprintf(buffer, sizeof(buffer), "Cohesion: %.1f      [ E (+) / D (-) ]", COHESION_WEIGHT);
    renderText(uiX, 170, buffer);

    snprintf(buffer, sizeof(buffer), "Radio Vision: %.1f  [ R (+) / F (-) ]", PERCEPTION_RADIUS);
    renderText(uiX, 210, buffer);

    renderText(uiX, WINDOW_HEIGHT - 50, "Boids actuales: " + std::to_string(NUM_BOIDS));
    renderText(uiX, WINDOW_HEIGHT - 30, "Cantidad: [Flecha Arriba / Abajo]");
    
    glutSwapBuffers();
}

// Bucle de actualización (Timer)
void timer(int value) {
    glutPostRedisplay();
    glutTimerFunc(16, timer, 0); // ~60 FPS
}

// 8. Controles (Teclas normales - Idéntico a tu lógica original sin límites)
void keyboard(unsigned char key, int x, int y) {
    switch (key) {
        case 'q': case 'Q': SEPARATION_WEIGHT += 0.1f; break;
        case 'a': case 'A': SEPARATION_WEIGHT -= 0.1f; break;
        case 'w': case 'W': ALIGNMENT_WEIGHT += 0.1f; break;
        case 's': case 'S': ALIGNMENT_WEIGHT -= 0.1f; break;
        case 'e': case 'E': COHESION_WEIGHT += 0.1f; break;
        case 'd': case 'D': COHESION_WEIGHT -= 0.1f; break;
        case 'r': case 'R': PERCEPTION_RADIUS += 5.0f; break;
        case 'f': case 'F': PERCEPTION_RADIUS -= 5.0f; break;
    }
}

// 8. Controles (Teclas especiales)
void specialKeys(int key, int x, int y) {
    if (key == GLUT_KEY_UP) {
        NUM_BOIDS += 5; initBoids(NUM_BOIDS);
    } else if (key == GLUT_KEY_DOWN) {
        if(NUM_BOIDS > 5) { NUM_BOIDS -= 5; initBoids(NUM_BOIDS); }
    }
}

int main(int argc, char** argv) {
    srand(static_cast<unsigned int>(time(0)));
    initBoids(NUM_BOIDS);

    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB);
    glutInitWindowSize(WINDOW_WIDTH, WINDOW_HEIGHT);
    glutCreateWindow("Laboratorio: Flocking Boids con UI Lateral");

    glClearColor(0.1f, 0.1f, 0.15f, 1.0f);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluOrtho2D(0, WINDOW_WIDTH, WINDOW_HEIGHT, 0); 
    glMatrixMode(GL_MODELVIEW);

    glutDisplayFunc(display);
    glutKeyboardFunc(keyboard);
    glutSpecialFunc(specialKeys);
    glutTimerFunc(16, timer, 0);

    glutMainLoop();
    return 0;
}