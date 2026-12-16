import type { CapacitorConfig } from '@capacitor/cli';

const config: CapacitorConfig = {
  appId: 'com.cvfp.kennypark',
  appName: 'Kenny CV Park',
  webDir: 'app',
  server: {
    androidScheme: 'http',
    cleartext: true,
  },
  android: {
    allowMixedContent: true,
    backgroundColor: '#090e14',
  },
};

export default config;
