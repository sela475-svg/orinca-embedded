package com.robot.token;

import org.springframework.beans.factory.annotation.Value;
import org.springframework.context.annotation.Configuration;
import org.springframework.web.servlet.config.annotation.CorsRegistry;
import org.springframework.web.servlet.config.annotation.WebMvcConfigurer;

/** 개발용 CORS. 웹 뷰어가 다른 오리진/포트에서 토큰 API 를 호출할 수 있게 한다. */
@Configuration
public class WebConfig implements WebMvcConfigurer {

    @Value("${web.cors-allowed-origins:*}")
    private String allowedOrigins;

    @Override
    public void addCorsMappings(CorsRegistry registry) {
        registry.addMapping("/api/**")
                .allowedOriginPatterns(allowedOrigins.split("\\s*,\\s*"))
                .allowedMethods("GET", "POST", "OPTIONS");
    }
}
