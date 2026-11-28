// RoboSystemOps CI (declarative). Status: IMPLEMENTED_NOT_RUN — no Jenkins server was available
// when this was written; see docs/ci/jenkins.md. Never flashes hardware or drives actuators.
pipeline {
  agent { label 'linux && docker' }
  options {
    disableConcurrentBuilds()
    timeout(time: 60, unit: 'MINUTES')
    buildDiscarder(logRotator(numToKeepStr: '20', artifactNumToKeepStr: '5'))
    timestamps()
  }
  parameters {
    booleanParam(name: 'RUN_ROS', defaultValue: false, description: 'ROS 2 Jazzy colcon build/test (stage blocked until ros_ws packages exist)')
    booleanParam(name: 'RUN_GAZEBO', defaultValue: false, description: 'Gazebo Harmonic headless tests')
    booleanParam(name: 'BUILD_ESP32', defaultValue: false, description: 'ESP-IDF v6.0.x cross-compile')
    booleanParam(name: 'RUN_EXTENDED_BENCHMARKS', defaultValue: false, description: 'repeated scenario seeds')
    booleanParam(name: 'RENDER_DOCS', defaultValue: false, description: 'regenerate docs/assets from runs')
  }
  environment {
    CMAKE_BUILD_PARALLEL_LEVEL = '2'
    PIP_DISABLE_PIP_VERSION_CHECK = '1'
  }
  stages {
    stage('Environment') {
      steps {
        sh 'python3 -m venv --system-site-packages .venv && .venv/bin/pip install -q -e ".[dev,viz]" "cmake==3.31.6" "ninja==1.11.1.4"'
        sh '.venv/bin/robosystemops doctor --json > doctor.json || true'
      }
    }
    stage('Secret scan & hygiene') {
      steps { sh '.venv/bin/robosystemops repo-check' }
    }
    stage('Generated files') {
      steps { sh '.venv/bin/robosystemops gen --check' }
    }
    stage('Portable core: Release') {
      steps { sh '.venv/bin/robosystemops build --preset host-release --test' }
    }
    stage('Sanitizers (ASan + UBSan)') {
      steps { sh '.venv/bin/robosystemops build --preset host-asan --test' }
    }
    stage('Clang strict + lint') {
      steps {
        sh '.venv/bin/robosystemops build --preset host-clang --test'
        sh '.venv/bin/robosystemops lint --tidy'
      }
    }
    stage('Python tests (incl. SIL gate)') {
      steps { sh '.venv/bin/python -m pytest -q --junitxml=reports/pytest.xml' }
    }
    stage('SIL fault matrix') {
      steps {
        sh '.venv/bin/robosystemops scenario run all --out runs/ci'
        sh '.venv/bin/robosystemops scenario matrix-report runs/ci --out reports/fault_matrix.md'
      }
    }
    stage('ROS 2 Jazzy') {
      when { expression { params.RUN_ROS } }
      steps { sh 'echo "BLOCKED: ROS 2 packages beyond rs_description are not implemented yet" && exit 1' }
    }
    stage('ESP32 cross-compile') {
      when { expression { params.BUILD_ESP32 } }
      steps { sh 'echo "BLOCKED: firmware/esp32 target not implemented yet" && exit 1' }
    }
    stage('Render docs') {
      when { expression { params.RENDER_DOCS } }
      steps { sh 'PYTHONPATH=python .venv/bin/python -m robosystemops_viz.render runs/ci reports/assets' }
    }
  }
  post {
    always {
      junit allowEmptyResults: false, testResults: 'reports/pytest.xml'
      archiveArtifacts artifacts: 'reports/**, runs/ci/*/result.json, runs/ci/*/summary.json, doctor.json', allowEmptyArchive: true
    }
  }
}
